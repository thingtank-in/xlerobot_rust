//! The robot behind the socket: two bus owners, the ownership rule, intents in, state out.
//!
//! Every client sends the same calls (docs/design/architecture.md). One connection may claim
//! control; the others read. Intents go to the bus owners as raw goals after unit conversion; the
//! bus threads apply the safety limits. `robot.stop` is accepted from anyone.

use std::collections::BTreeMap;
use std::sync::Mutex;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use xlerobot_bus::calib::load_lerobot_calibration;
use xlerobot_bus::{BusOwner, Mode, Motor, MotorKind, Safety};
use xlerobot_ipc::{BaseState, BusStats, Health, JointState, RobotState, Unit};

use crate::Config;

/// How long a base command keeps the wheels turning without a new one.
pub const BASE_TTL: Duration = Duration::from_millis(500);

pub struct Robot {
    pub owners: BTreeMap<String, BusOwner>,
    /// Which bus carries each device prefix (`left_arm_` -> "left" bus).
    pub devices: BTreeMap<String, String>,
    pub owner_conn: Mutex<Option<(u64, String)>>,
    pub started: Instant,
    pub home_deg: BTreeMap<String, f64>,
    pub safety: Safety,
}

impl Robot {
    pub fn start(cfg: &Config) -> Result<Self> {
        let calib_path = expand_home(&cfg.calibration);
        let all = load_lerobot_calibration(&calib_path, "").context("calibration")?;
        let mut owners = BTreeMap::new();
        let mut devices = BTreeMap::new();
        for (bus_name, arm) in &cfg.arms {
            let mut motors = Vec::new();
            let mut prefixes = vec![arm.calib_prefix.clone()];
            prefixes.extend(arm.also.iter().cloned());
            for p in &prefixes {
                devices.insert(p.clone(), bus_name.clone());
                for (name, c) in &all {
                    if name.starts_with(p) {
                        motors.push(Motor::from_calib(name, c));
                    }
                }
            }
            anyhow::ensure!(!motors.is_empty(), "no motors for bus {bus_name}");
            let owner = BusOwner::start(&arm.port, motors, cfg.safety.clone(), arm.bus_marker_id)
                .with_context(|| format!("bus {bus_name}"))?;
            println!(
                "bus {bus_name}: {} on {} ({} motors: {})",
                arm.calib_prefix,
                arm.port,
                owner.motors.len(),
                owner
                    .motors
                    .iter()
                    .map(|m| m.name.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            );
            owners.insert(bus_name.clone(), owner);
        }
        Ok(Self {
            owners,
            devices,
            owner_conn: Mutex::new(None),
            started: Instant::now(),
            home_deg: cfg.home_deg.clone(),
            safety: cfg.safety.clone(),
        })
    }

    pub fn t_ns(&self) -> u64 {
        self.started.elapsed().as_nanos() as u64
    }

    fn joint_state(m: &Motor, j: &xlerobot_bus::JointSample) -> JointState {
        JointState {
            name: m.name.clone(),
            raw: j.raw,
            deg: m.calib.raw_to_deg(j.raw),
            norm: m.norm(j.raw),
            goal_raw: j.goal_raw,
            load: j.load,
            temp_c: j.temp_c,
        }
    }

    pub fn state(&self) -> RobotState {
        let mut arms = BTreeMap::new();
        let mut head = Vec::new();
        let mut bus = BTreeMap::new();
        let mut mode = "idle".to_string();
        let mut seq = 0;
        let mut base = BaseState::default();
        let mut faults = Vec::new();
        for (bus_name, o) in &self.owners {
            let s = o.snapshot();
            seq = seq.max(s.seq);
            if let Some(f) = &s.fault {
                faults.push(format!("{bus_name}: {f}"));
            }
            match s.mode {
                Mode::Fault => mode = "fault".into(),
                Mode::Enabled if mode != "fault" => mode = "enabled".into(),
                _ => {}
            }
            bus.insert(
                bus_name.clone(),
                BusStats {
                    rate_hz: s.rate_hz,
                    errors: s.errors,
                },
            );
            let mut arm_joints = Vec::new();
            for (m, j) in o.motors.iter().zip(&s.joints) {
                match m.kind {
                    MotorKind::Arm => arm_joints.push(Self::joint_state(m, j)),
                    MotorKind::Head => head.push(Self::joint_state(m, j)),
                    MotorKind::Wheel => {}
                }
            }
            if o.motors.iter().any(|m| m.kind == MotorKind::Wheel) {
                base.watchdog_ok = s.base_watchdog_ok;
            }
            arms.insert(bus_name.clone(), arm_joints);
        }
        RobotState {
            t_ns: self.t_ns(),
            seq,
            mode,
            owner: self.owner_conn.lock().unwrap().as_ref().map(|(_, n)| n.clone()),
            fault: (!faults.is_empty()).then(|| faults.join("; ")),
            arms,
            head,
            base,
            bus,
        }
    }

    pub fn health(&self) -> Health {
        let mut errors = 0;
        let mut max_temp = 0u8;
        let mut min_rate = f64::MAX;
        let mut detail = Vec::new();
        for (name, o) in &self.owners {
            let s = o.snapshot();
            errors += s.errors;
            min_rate = min_rate.min(s.rate_hz);
            for j in &s.joints {
                if let Some(t) = j.temp_c {
                    max_temp = max_temp.max(t);
                }
            }
            if let Some(f) = &s.fault {
                detail.push(format!("{name}: {f}"));
            }
        }
        let verdict = if !detail.is_empty() {
            "unhealthy"
        } else if min_rate < 100.0 || !self.safety.temperature_ok(max_temp) {
            "degraded"
        } else {
            "healthy"
        };
        Health {
            loop_hz: if min_rate == f64::MAX { 0.0 } else { min_rate },
            missed_ticks: 0,
            bus_errors: errors,
            max_temp_c: max_temp,
            voltage_v: None,
            verdict: verdict.into(),
            detail: detail.join("; "),
        }
    }

    /// Convert one joint intent to raw steps and hand it to the bus.
    pub fn set_joint(&self, prefix: &str, joint: &str, value: f64, unit: Unit) -> Result<()> {
        let bus = self
            .devices
            .get(prefix)
            .with_context(|| format!("unknown device {prefix}"))?;
        let o = &self.owners[bus];
        let name = format!("{prefix}{joint}");
        let idx = o
            .motor_index(&name)
            .with_context(|| format!("unknown joint {name}"))?;
        let m = &o.motors[idx];
        let raw = match unit {
            Unit::Raw => value.round() as i32,
            Unit::Deg => m.calib.deg_to_raw(value),
            Unit::Norm => m.norm_to_raw(value),
        };
        o.set_goal_raw(idx, raw);
        Ok(())
    }

    pub fn set_base(&self, vx: f64, vy: f64, wz: f64) -> Result<()> {
        let bus = self.devices.get("base_").context("no base on any bus")?;
        self.owners[bus].set_base(vx, vy, wz, BASE_TTL);
        Ok(())
    }

    pub fn enable(&self, on: bool) {
        for o in self.owners.values() {
            o.enable(on);
        }
    }

    pub fn stop(&self) {
        for o in self.owners.values() {
            o.stop();
        }
    }

    /// Send every arm and head joint to its home pose (config `[home_deg]`, default 0 deg, gripper 0 %).
    pub fn home(&self) -> Result<()> {
        for o in self.owners.values() {
            for (i, m) in o.motors.iter().enumerate() {
                if m.kind == MotorKind::Wheel {
                    continue;
                }
                let raw = if m.is_gripper() {
                    m.calib.pct_to_raw(*self.home_deg.get(&m.name).unwrap_or(&0.0))
                } else {
                    m.calib.deg_to_raw(*self.home_deg.get(&m.name).unwrap_or(&0.0))
                };
                o.set_goal_raw(i, raw);
            }
        }
        Ok(())
    }
}

pub fn expand_home(p: &str) -> std::path::PathBuf {
    match p.strip_prefix("~/") {
        Some(rest) => std::path::PathBuf::from(std::env::var("HOME").unwrap_or_default()).join(rest),
        None => std::path::PathBuf::from(p),
    }
}
