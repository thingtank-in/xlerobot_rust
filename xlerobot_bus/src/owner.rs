//! One thread owns one serial port: it reads every motor as fast as the bus allows, keeps the newest
//! sample in a cache, and writes the goals the runtime hands it through the safety layer. The
//! control loop, the socket clients and the logger all read the cache; none of them touches the
//! port. (docs/design/architecture.md, "Threads and data flow")
//!
//! Intents are slots, not queues: a new arm goal replaces the previous one, a base command carries
//! a deadline and the wheels stop when it passes (500 ms watchdog, like the Python bridge).

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};

use crate::base::{WHEEL_IDS, body_to_wheel_raw};
use crate::calib::{Calib, MotorCalib};
use crate::safety::Safety;
use crate::servo::{
    ADDR_GOAL_VELOCITY, ADDR_OPERATING_MODE, Bus, FULL_TURN, MODE_POSITION, MODE_VELOCITY, POSITION_SIGN_BIT,
    STEPS_PER_REV, sm_encode,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorKind {
    Arm,
    Head,
    Wheel,
}

/// One motor on this bus, with its calibration.
#[derive(Debug, Clone)]
pub struct Motor {
    /// Full LeRobot name, e.g. `left_arm_shoulder_pan`, `head_motor_1`, `base_left_wheel`.
    pub name: String,
    pub id: u8,
    pub kind: MotorKind,
    pub calib: Calib,
}

impl Motor {
    pub fn from_calib(name: &str, c: &MotorCalib) -> Self {
        let kind = if name.starts_with("base_") {
            MotorKind::Wheel
        } else if name.starts_with("head_") {
            MotorKind::Head
        } else {
            MotorKind::Arm
        };
        Self {
            name: name.to_string(),
            id: c.id,
            kind,
            calib: c.calib(),
        }
    }

    pub fn is_gripper(&self) -> bool {
        self.name.ends_with("gripper")
    }

    /// LeRobot's normalised value: -100..100 over the range for joints, 0..100 for the gripper.
    pub fn norm(&self, raw: i32) -> f64 {
        if self.is_gripper() {
            self.calib.raw_to_pct(raw)
        } else {
            self.calib.raw_to_pct(raw) * 2.0 - 100.0
        }
    }

    pub fn norm_to_raw(&self, v: f64) -> i32 {
        if self.is_gripper() {
            self.calib.pct_to_raw(v)
        } else {
            self.calib.pct_to_raw((v.clamp(-100.0, 100.0) + 100.0) / 2.0)
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Torque off, reading only.
    Idle,
    /// Torque on, goals applied.
    Enabled,
    /// Something tripped (temperature, bus errors): torque off, goals ignored until `enable`.
    Fault,
}

#[derive(Debug, Clone)]
pub struct JointSample {
    pub raw: i32,
    pub speed: i32,
    pub load: i32,
    pub temp_c: Option<u8>,
    /// The goal last written for this motor, raw steps.
    pub goal_raw: Option<i32>,
}

/// The newest reading of every motor on the bus.
#[derive(Debug, Clone)]
pub struct BusSnapshot {
    pub stamp: Instant,
    pub seq: u64,
    pub mode: Mode,
    pub fault: Option<String>,
    pub joints: Vec<JointSample>,
    pub rate_hz: f64,
    pub errors: u64,
    pub wheel_raw: [i32; 3],
    pub base_watchdog_ok: bool,
}

#[derive(Debug, Default)]
struct Intents {
    /// Raw goal per motor index, for arm and head motors.
    goals: BTreeMap<usize, i32>,
    /// Base command and when it expires.
    base: Option<([i32; 3], Instant)>,
    want_enabled: Option<bool>,
    stop: bool,
}

struct Shared {
    snapshot: Mutex<BusSnapshot>,
    intents: Mutex<Intents>,
    quit: AtomicBool,
}

/// Handle to a bus thread. Dropping it releases torque and stops the thread.
pub struct BusOwner {
    pub port: String,
    pub motors: Vec<Motor>,
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl BusOwner {
    /// Open the port, ping every motor, start the thread with torque off.
    pub fn start(port: &str, motors: Vec<Motor>, safety: Safety, marker_id: u8) -> Result<Self> {
        let mut bus = Bus::open(port)?;
        for m in &motors {
            if !bus.ping(m.id) {
                anyhow::bail!("{port}: motor {} (id {}) does not reply", m.name, m.id);
            }
        }
        if !bus.ping(marker_id) {
            anyhow::bail!("{port}: marker id {marker_id} absent; is this the right port?");
        }
        for m in &motors {
            bus.set_torque(m.id, false).with_context(|| m.name.clone())?;
        }
        let snapshot = BusSnapshot {
            stamp: Instant::now(),
            seq: 0,
            mode: Mode::Idle,
            fault: None,
            joints: motors
                .iter()
                .map(|_| JointSample {
                    raw: 0,
                    speed: 0,
                    load: 0,
                    temp_c: None,
                    goal_raw: None,
                })
                .collect(),
            rate_hz: 0.0,
            errors: 0,
            wheel_raw: [0; 3],
            base_watchdog_ok: true,
        };
        let shared = Arc::new(Shared {
            snapshot: Mutex::new(snapshot),
            intents: Mutex::new(Intents::default()),
            quit: AtomicBool::new(false),
        });
        let thread = {
            let shared = shared.clone();
            let motors = motors.clone();
            let port = port.to_string();
            std::thread::Builder::new()
                .name(format!("bus {port}"))
                .spawn(move || run(bus, motors, safety, shared))?
        };
        Ok(Self {
            port: port.to_string(),
            motors,
            shared,
            thread: Some(thread),
        })
    }

    pub fn snapshot(&self) -> BusSnapshot {
        self.shared.snapshot.lock().unwrap().clone()
    }

    pub fn motor_index(&self, name: &str) -> Option<usize> {
        self.motors.iter().position(|m| m.name == name)
    }

    /// Set the raw goal of one motor (arm or head). Applied by the thread through the safety layer.
    pub fn set_goal_raw(&self, index: usize, raw: i32) {
        self.shared.intents.lock().unwrap().goals.insert(index, raw);
    }

    /// Body velocity for the base; the wheels stop `ttl` after the last call.
    pub fn set_base(&self, vx: f64, vy: f64, wz_degps: f64, ttl: Duration) {
        let raw = body_to_wheel_raw(vx, vy, wz_degps);
        self.shared.intents.lock().unwrap().base = Some((raw, Instant::now() + ttl));
    }

    pub fn enable(&self, on: bool) {
        self.shared.intents.lock().unwrap().want_enabled = Some(on);
    }

    /// Drop every goal, stop the base now.
    pub fn stop(&self) {
        let mut i = self.shared.intents.lock().unwrap();
        i.goals.clear();
        i.base = None;
        i.stop = true;
    }
}

impl Drop for BusOwner {
    fn drop(&mut self) {
        self.shared.quit.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn run(mut bus: Bus, motors: Vec<Motor>, safety: Safety, shared: Arc<Shared>) {
    let ids: Vec<u8> = motors.iter().map(|m| m.id).collect();
    let wheel_idx: Vec<usize> = motors
        .iter()
        .enumerate()
        .filter(|(_, m)| m.kind == MotorKind::Wheel)
        .map(|(i, _)| i)
        .collect();
    let mut mode = Mode::Idle;
    let mut fault: Option<String> = None;
    let mut seq = 0u64;
    let mut errors = 0u64;
    let mut consecutive_errors = 0u32;
    let mut goal_raw: Vec<Option<i32>> = vec![None; motors.len()];
    let mut temps: Vec<Option<u8>> = vec![None; motors.len()];
    let mut temp_strikes: Vec<u8> = vec![0; motors.len()];
    let mut temp_cursor = 0usize;
    let mut rate_window = (Instant::now(), 0u32);
    let mut rate_hz = 0.0;
    let mut last_wheels = [0i32; 3];
    let mut wheels_written_zero = true;
    let max_step = (safety.max_step_deg * STEPS_PER_REV / 360.0).round() as i32;

    while !shared.quit.load(Ordering::SeqCst) {
        let tick = Instant::now();
        // 1. Read everything.
        let state = match bus.read_state(&ids) {
            Ok(s) => {
                consecutive_errors = 0;
                Some(s)
            }
            Err(e) => {
                errors += 1;
                consecutive_errors += 1;
                if errors <= 5 || errors % 200 == 0 {
                    eprintln!("{}: read error #{errors}: {e:#}", bus.port);
                }
                if consecutive_errors >= safety.max_comm_errors && mode == Mode::Enabled {
                    fault = Some(format!("{consecutive_errors} consecutive bus errors"));
                }
                None
            }
        };
        // One temperature per tick, round robin: 9 motors in ~45 ms. A single reading never
        // trips the fault: a corrupted reply once reported a cold wheel at 65 C and cut the whole
        // bus. Real heating is slow, so a reading that jumps more than 10 C from the last one is
        // dropped, and the limit must be exceeded on three consecutive readings of that motor.
        if !motors.is_empty() {
            let c = temp_cursor;
            if let Ok(t) = bus.temperature_c(ids[c]) {
                let plausible = t <= 100 && temps[c].is_none_or(|p| t.abs_diff(p) <= 10);
                if !plausible {
                    eprintln!(
                        "{}: {} reported {t} C (last {:?}), ignored",
                        bus.port, motors[c].name, temps[c]
                    );
                } else {
                    temps[c] = Some(t);
                    if safety.temperature_ok(t) {
                        temp_strikes[c] = 0;
                    } else {
                        temp_strikes[c] += 1;
                        if temp_strikes[c] >= 3 && mode == Mode::Enabled {
                            fault = Some(format!("{} at {t} C", motors[c].name));
                        }
                    }
                }
            }
            temp_cursor = (c + 1) % motors.len();
        }

        // 2. Intents.
        let (goals, base, want_enabled, stop) = {
            let mut i = shared.intents.lock().unwrap();
            let want = i.want_enabled.take();
            let stop = std::mem::take(&mut i.stop);
            let base = i.base.filter(|(_, deadline)| *deadline > tick).map(|(r, _)| r);
            if base.is_none() {
                i.base = None;
            }
            (i.goals.clone(), base, want, stop)
        };
        if let Some(f) = fault.take() {
            if mode != Mode::Fault {
                eprintln!("{}: FAULT {f}, torque off", bus.port);
                for m in &motors {
                    let _ = bus.set_torque(m.id, false);
                }
                mode = Mode::Fault;
                fault = Some(f);
                goal_raw.iter_mut().for_each(|g| *g = None);
                shared.intents.lock().unwrap().goals.clear();
            } else {
                fault = Some(f);
            }
        }
        if let Some(on) = want_enabled {
            if on && mode != Mode::Enabled {
                // Hold where we are: goals start at the present positions.
                if let Some(s) = &state {
                    for (i, m) in motors.iter().enumerate() {
                        match m.kind {
                            MotorKind::Wheel => {
                                let _ = bus.set_torque(m.id, false);
                                let _ = bus.write_u8(m.id, ADDR_OPERATING_MODE, MODE_VELOCITY);
                                let _ = bus.write_u16(m.id, ADDR_GOAL_VELOCITY, 0);
                            }
                            _ => {
                                let _ = bus.write_u8(m.id, ADDR_OPERATING_MODE, MODE_POSITION);
                                goal_raw[i] = Some(s[i].pos);
                                let _ = bus.write_goal_positions(&[m.id], &[s[i].pos]);
                            }
                        }
                        let _ = bus.set_torque(m.id, true);
                    }
                    mode = Mode::Enabled;
                    fault = None;
                    shared.intents.lock().unwrap().goals.clear();
                }
            } else if !on {
                for m in &motors {
                    let _ = bus.set_torque(m.id, false);
                }
                goal_raw.iter_mut().for_each(|g| *g = None);
                mode = Mode::Idle;
                fault = None;
            }
        }
        if stop {
            last_wheels = [0; 3];
        }

        // 3. Write goals through the safety layer.
        if mode == Mode::Enabled
            && let Some(s) = &state
        {
            let mut write_ids = Vec::new();
            let mut write_steps = Vec::new();
            for (i, m) in motors.iter().enumerate() {
                if m.kind == MotorKind::Wheel {
                    continue;
                }
                let Some(&want) = goals.get(&i) else { continue };
                let present = s[i].pos;
                let (lo, hi) = (m.calib.range_min, m.calib.range_max);
                let margin = (safety.limit_margin_deg * STEPS_PER_REV / 360.0).round() as i32;
                let clamped = want.clamp(lo + margin, hi - margin);
                let stepped = clamped.clamp(present - max_step, present + max_step);
                if goal_raw[i] != Some(stepped) {
                    goal_raw[i] = Some(stepped);
                    write_ids.push(m.id);
                    write_steps.push(stepped);
                }
            }
            if !write_ids.is_empty() && bus.write_goal_positions(&write_ids, &write_steps).is_err() {
                errors += 1;
            }
            if !wheel_idx.is_empty() {
                let wheels = base.unwrap_or([0; 3]);
                if wheels != last_wheels || (wheels == [0; 3] && !wheels_written_zero) {
                    let wids: Vec<u8> = WHEEL_IDS.to_vec();
                    let data: Vec<Vec<u8>> = wheels
                        .iter()
                        .map(|v| sm_encode(*v, POSITION_SIGN_BIT).to_le_bytes().to_vec())
                        .collect();
                    for (id, d) in wids.iter().zip(data) {
                        let _ = bus.write_u16(*id, ADDR_GOAL_VELOCITY, u16::from_le_bytes([d[0], d[1]]));
                    }
                    last_wheels = wheels;
                    wheels_written_zero = wheels == [0; 3];
                }
            }
        }

        // 4. Publish.
        rate_window.1 += 1;
        if rate_window.0.elapsed() >= Duration::from_secs(1) {
            rate_hz = rate_window.1 as f64 / rate_window.0.elapsed().as_secs_f64();
            rate_window = (Instant::now(), 0);
        }
        if let Some(s) = &state {
            seq += 1;
            let mut snap = shared.snapshot.lock().unwrap();
            snap.stamp = tick;
            snap.seq = seq;
            snap.mode = mode;
            snap.fault = fault.clone();
            snap.rate_hz = rate_hz;
            snap.errors = errors;
            snap.wheel_raw = last_wheels;
            snap.base_watchdog_ok = base.is_some();
            for (i, j) in snap.joints.iter_mut().enumerate() {
                j.raw = s[i].pos;
                j.speed = s[i].speed;
                j.load = s[i].load;
                j.temp_c = temps[i];
                j.goal_raw = goal_raw[i];
            }
        } else {
            let mut snap = shared.snapshot.lock().unwrap();
            snap.errors = errors;
            snap.mode = mode;
            snap.fault = fault.clone();
        }
        // Pace: the bus itself takes ~1.5 ms; cap the loop near 200 Hz to leave the bus idle time.
        let spent = tick.elapsed();
        if spent < Duration::from_millis(5) {
            std::thread::sleep(Duration::from_millis(5) - spent);
        }
    }
    for m in &motors {
        let _ = bus.set_torque(m.id, false);
    }
    let _ = FULL_TURN;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motor_kinds_and_normalisation() {
        let c = MotorCalib {
            id: 6,
            drive_mode: 0,
            homing_offset: 0,
            range_min: 2000,
            range_max: 3000,
        };
        let g = Motor::from_calib("left_arm_gripper", &c);
        assert_eq!(g.kind, MotorKind::Arm);
        assert!(g.is_gripper());
        assert_eq!(g.norm(2500), 50.0);
        assert_eq!(g.norm_to_raw(100.0), 3000);
        let j = Motor::from_calib("left_arm_wrist_flex", &c);
        assert_eq!(j.norm(2000), -100.0);
        assert_eq!(j.norm(2500), 0.0);
        assert_eq!(j.norm_to_raw(0.0), 2500);
        assert_eq!(Motor::from_calib("head_motor_1", &c).kind, MotorKind::Head);
        assert_eq!(Motor::from_calib("base_left_wheel", &c).kind, MotorKind::Wheel);
    }
}
