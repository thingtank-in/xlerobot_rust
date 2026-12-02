//! Feetech STS3215 access on top of `rustypot`.
//!
//! Register addresses are the STS3215 control table, the same as rustypot and LeRobot. The bus
//! runs at 1 Mbaud; one 6-motor sync read of position, speed and load takes about 1.2 ms
//! (measured on XLeRobot, 2026-11), and a sync write needs no reply.

use std::time::Duration;

use anyhow::{Context, Result, anyhow, bail};
use rustypot::servo::feetech::sts3215::Sts3215Controller;

pub const ADDR_HOMING_OFFSET: u8 = 31;
pub const ADDR_OPERATING_MODE: u8 = 33;
pub const ADDR_TORQUE_ENABLE: u8 = 40;
pub const ADDR_GOAL_POSITION: u8 = 42;
pub const ADDR_TORQUE_LIMIT: u8 = 48;
pub const ADDR_PRESENT_POSITION: u8 = 56; // 56 pos(2) 58 speed(2) 60 load(2)
pub const ADDR_PRESENT_VOLTAGE: u8 = 62;
pub const ADDR_PRESENT_TEMPERATURE: u8 = 63;
pub const ADDR_STATUS: u8 = 65;

pub const MODE_POSITION: u8 = 0;
pub const STEPS_PER_REV: f64 = 4096.0;
pub const BAUD: u32 = 1_000_000;

/// Decode a sign-magnitude register value with the sign in `bit`.
pub fn sm_decode(raw: u16, bit: u8) -> i32 {
    let mag = (raw & ((1u16 << bit) - 1)) as i32;
    if raw & (1u16 << bit) != 0 { -mag } else { mag }
}

/// Encode a signed value as sign-magnitude with the sign in `bit`.
pub fn sm_encode(value: i32, bit: u8) -> u16 {
    let mag = value.unsigned_abs().min((1u32 << bit) - 1) as u16;
    if value < 0 { mag | (1u16 << bit) } else { mag }
}

/// `a - b` on the 4096-step circle, in -2048..2047.
pub fn wrap_diff(a: i32, b: i32) -> i32 {
    (a - b + 2048).rem_euclid(4096) - 2048
}

/// One motor as read by a sync read: raw steps, with the homing offset already applied by the motor.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RawState {
    /// Present position, 0..4095.
    pub pos: i32,
    /// Present speed, steps per second, signed.
    pub speed: i32,
    /// Present load, 0.1 % of maximum output, signed.
    pub load: i32,
}

impl RawState {
    pub fn speed_radps(&self) -> f64 {
        self.speed as f64 * 2.0 * std::f64::consts::PI / STEPS_PER_REV
    }

    /// Decode the six bytes a sync read returns per motor.
    pub fn from_bytes(b: &[u8]) -> Self {
        Self {
            pos: sm_decode(u16::from_le_bytes([b[0], b[1]]), 15).rem_euclid(4096),
            speed: sm_decode(u16::from_le_bytes([b[2], b[3]]), 15),
            load: sm_decode(u16::from_le_bytes([b[4], b[5]]), 10),
        }
    }
}

/// One serial port, one owner. Not `Send` on purpose: it lives on its bus thread.
pub struct Bus {
    pub port: String,
    c: Sts3215Controller,
}

impl Bus {
    pub fn open(port: &str) -> Result<Self> {
        let sp = serialport::new(port, BAUD)
            .timeout(Duration::from_millis(20))
            .open()
            .with_context(|| {
                format!("open {port} (is the XLeRobot host/bridge still running? is the user in 'dialout'?)")
            })?;
        let c = Sts3215Controller::new().with_protocol_v1().with_serial_port(sp);
        Ok(Self {
            port: port.to_string(),
            c,
        })
    }

    fn err(e: Box<dyn std::error::Error>) -> anyhow::Error {
        anyhow!("{e}")
    }

    pub fn ping(&mut self, id: u8) -> bool {
        self.c.ping(id).unwrap_or(false)
    }

    pub fn read_u8(&mut self, id: u8, addr: u8) -> Result<u8> {
        let v = self.c.read_raw_data(id, addr, 1).map_err(Self::err)?;
        Ok(v[0])
    }

    pub fn read_u16(&mut self, id: u8, addr: u8) -> Result<u16> {
        let v = self.c.read_raw_data(id, addr, 2).map_err(Self::err)?;
        Ok(u16::from_le_bytes([v[0], v[1]]))
    }

    pub fn write_u8(&mut self, id: u8, addr: u8, v: u8) -> Result<()> {
        self.c.write_raw_data(id, addr, vec![v]).map_err(Self::err)
    }

    pub fn write_u16(&mut self, id: u8, addr: u8, v: u16) -> Result<()> {
        self.c
            .write_raw_data(id, addr, v.to_le_bytes().to_vec())
            .map_err(Self::err)
    }

    /// One sync-read transaction: position, speed and load of every id.
    pub fn read_state(&mut self, ids: &[u8]) -> Result<Vec<RawState>> {
        let rows = self
            .c
            .sync_read_raw_data(ids, ADDR_PRESENT_POSITION, 6)
            .map_err(Self::err)?;
        if rows.len() != ids.len() {
            bail!("sync read returned {} of {} motors", rows.len(), ids.len());
        }
        Ok(rows.iter().map(|b| RawState::from_bytes(b)).collect())
    }

    /// One sync-write transaction (no reply): goal position in raw steps, per id.
    pub fn write_goal_positions(&mut self, ids: &[u8], steps: &[i32]) -> Result<()> {
        let data: Vec<Vec<u8>> = steps
            .iter()
            .map(|&s| (s.rem_euclid(4096) as u16).to_le_bytes().to_vec())
            .collect();
        self.c
            .sync_write_raw_data(ids, ADDR_GOAL_POSITION, &data)
            .map_err(Self::err)
    }

    /// Torque on/off. The EEPROM lock is never touched, so a power cycle brings the motor back in
    /// its saved (position) mode.
    pub fn set_torque(&mut self, id: u8, on: bool) -> Result<()> {
        self.write_u8(id, ADDR_TORQUE_ENABLE, on as u8)
            .with_context(|| format!("motor {id}: torque"))
    }

    pub fn temperature_c(&mut self, id: u8) -> Result<u8> {
        self.read_u8(id, ADDR_PRESENT_TEMPERATURE)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sign_magnitude_roundtrip() {
        for v in [-1000, -1, 0, 1, 1000] {
            assert_eq!(sm_decode(sm_encode(v, 10), 10), v);
        }
        assert_eq!(sm_encode(5000, 10), 1023, "clamps to the field");
        assert_eq!(sm_decode(0x8005, 15), -5);
    }

    #[test]
    fn wrap_diff_is_shortest_way_round() {
        assert_eq!(wrap_diff(10, 4090), 16);
        assert_eq!(wrap_diff(4090, 10), -16);
        assert_eq!(wrap_diff(2048, 0), -2048);
    }

    #[test]
    fn raw_state_decodes_sync_read_row() {
        let s = RawState::from_bytes(&[0x00, 0x08, 0x10, 0x80, 0x64, 0x04]);
        assert_eq!(
            s,
            RawState {
                pos: 2048,
                speed: -16,
                load: -100
            }
        );
    }
}
