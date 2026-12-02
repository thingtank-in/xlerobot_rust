//! LeRobot calibration: one JSON file for the whole XLeRobot, one entry per motor.
//!
//! XLeRobot keeps `left_arm_shoulder_pan`, `right_arm_gripper`, `head_motor_1`, ... in one file
//! (`~/.cache/huggingface/lerobot/calibration/robots/xlerobot/<id>.json`). The motor applies
//! `homing_offset` itself, so what the bus reads is already in the calibrated frame; this module
//! only turns raw steps into LeRobot degrees and back, the same formula the Python stack uses,
//! so home files and poses recorded there stay valid.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Context, Result};
use serde::Deserialize;

#[derive(Debug, Clone, Copy, Deserialize, PartialEq, Eq)]
pub struct MotorCalib {
    pub id: u8,
    #[serde(default)]
    pub drive_mode: i32,
    pub homing_offset: i32,
    pub range_min: i32,
    pub range_max: i32,
}

impl MotorCalib {
    pub fn calib(&self) -> Calib {
        Calib {
            range_min: self.range_min,
            range_max: self.range_max,
        }
    }
}

/// The usable range of one joint in raw steps, and the LeRobot normalisations.
#[derive(Debug, Clone, Copy, Deserialize, PartialEq, Eq)]
pub struct Calib {
    pub range_min: i32,
    pub range_max: i32,
}

impl Calib {
    pub fn mid(&self) -> f64 {
        (self.range_min + self.range_max) as f64 / 2.0
    }

    /// LeRobot DEGREES normalisation: (raw - mid) * 360 / 4095.
    pub fn raw_to_deg(&self, raw: i32) -> f64 {
        (raw as f64 - self.mid()) * 360.0 / 4095.0
    }

    pub fn deg_to_raw(&self, deg: f64) -> i32 {
        (deg * 4095.0 / 360.0 + self.mid()).round() as i32
    }

    pub fn raw_to_rad(&self, raw: i32) -> f64 {
        self.raw_to_deg(raw).to_radians()
    }

    pub fn deg_range(&self) -> (f64, f64) {
        (self.raw_to_deg(self.range_min), self.raw_to_deg(self.range_max))
    }

    /// LeRobot RANGE_0_100 normalisation (the gripper).
    pub fn raw_to_pct(&self, raw: i32) -> f64 {
        (raw - self.range_min) as f64 * 100.0 / (self.range_max - self.range_min) as f64
    }

    pub fn pct_to_raw(&self, pct: f64) -> i32 {
        self.range_min
            + (pct.clamp(0.0, 100.0) / 100.0 * (self.range_max - self.range_min) as f64).round() as i32
    }
}

/// Parse a LeRobot calibration JSON. `prefix` selects one device's motors (`left_arm_`,
/// `right_arm_`, `head_`, `base_`) and is stripped from the keys; an empty prefix keeps everything.
pub fn parse_lerobot_calibration(json: &str, prefix: &str) -> Result<BTreeMap<String, MotorCalib>> {
    let all: BTreeMap<String, MotorCalib> = serde_json::from_str(json).context("parse calibration JSON")?;
    Ok(all
        .into_iter()
        .filter_map(|(k, v)| k.strip_prefix(prefix).map(|rest| (rest.to_string(), v)))
        .collect())
}

pub fn load_lerobot_calibration(path: &Path, prefix: &str) -> Result<BTreeMap<String, MotorCalib>> {
    let text = std::fs::read_to_string(path).with_context(|| format!("read {}", path.display()))?;
    parse_lerobot_calibration(&text, prefix)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"{
        "left_arm_shoulder_pan": {"id": 1, "drive_mode": 0, "homing_offset": -12, "range_min": 1000, "range_max": 3000},
        "left_arm_gripper": {"id": 6, "drive_mode": 0, "homing_offset": 0, "range_min": 2000, "range_max": 3200},
        "right_arm_shoulder_pan": {"id": 1, "drive_mode": 0, "homing_offset": 5, "range_min": 1100, "range_max": 3100},
        "head_motor_1": {"id": 7, "drive_mode": 0, "homing_offset": 0, "range_min": 0, "range_max": 4095}
    }"#;

    #[test]
    fn prefix_selects_one_device() {
        let left = parse_lerobot_calibration(SAMPLE, "left_arm_").unwrap();
        assert_eq!(
            left.keys().cloned().collect::<Vec<_>>(),
            ["gripper", "shoulder_pan"]
        );
        assert_eq!(left["shoulder_pan"].homing_offset, -12);
        let head = parse_lerobot_calibration(SAMPLE, "head_").unwrap();
        assert_eq!(head["motor_1"].id, 7);
        assert_eq!(parse_lerobot_calibration(SAMPLE, "").unwrap().len(), 4);
    }

    #[test]
    fn degrees_match_lerobot_formula() {
        let c = Calib {
            range_min: 1000,
            range_max: 3000,
        };
        assert_eq!(c.raw_to_deg(2000), 0.0);
        assert!((c.raw_to_deg(3000) - 1000.0 * 360.0 / 4095.0).abs() < 1e-9);
        assert_eq!(c.deg_to_raw(c.raw_to_deg(2500)), 2500);
        assert_eq!(c.raw_to_pct(1500), 25.0);
        assert_eq!(c.pct_to_raw(100.0), 3000);
    }
}
