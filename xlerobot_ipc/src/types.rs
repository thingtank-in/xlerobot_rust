//! The values that cross the socket: robot state, health, intents, camera descriptions.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

/// Which frame a joint value is in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum Unit {
    /// LeRobot degrees: 0 at the middle of the calibrated range.
    #[default]
    Deg,
    /// LeRobot normalised: -100..100 for joints, 0..100 for the gripper.
    Norm,
    /// Encoder steps 0..4095 as the motor reports them.
    Raw,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointState {
    pub name: String,
    pub raw: i32,
    pub deg: f64,
    pub norm: f64,
    #[serde(default)]
    pub goal_raw: Option<i32>,
    /// Signed, 0.1 % of maximum output.
    pub load: i32,
    #[serde(default)]
    pub temp_c: Option<u8>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct BaseState {
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
    pub watchdog_ok: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct BusStats {
    pub rate_hz: f64,
    pub errors: u64,
}

/// One `robot.state` notification: the newest cached values, never a blocking read.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct RobotState {
    /// `CLOCK_MONOTONIC` nanoseconds when the joints were read.
    pub t_ns: u64,
    pub seq: u64,
    /// `idle`, `enabled`, `hold` or `fault`.
    pub mode: String,
    #[serde(default)]
    pub owner: Option<String>,
    /// Why a bus is in `fault`, per bus name, e.g. `right: base_left_wheel at 66 C`. Cleared by
    /// `robot.enable`.
    #[serde(default)]
    pub fault: Option<String>,
    /// Keys `left` and `right`.
    pub arms: BTreeMap<String, Vec<JointState>>,
    pub head: Vec<JointState>,
    pub base: BaseState,
    pub bus: BTreeMap<String, BusStats>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct Health {
    pub loop_hz: f64,
    pub missed_ticks: u64,
    pub bus_errors: u64,
    pub max_temp_c: u8,
    #[serde(default)]
    pub voltage_v: Option<f64>,
    /// `healthy`, `degraded` or `unhealthy`.
    pub verdict: String,
    pub detail: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ArmIntent {
    /// `left` or `right`.
    pub arm: String,
    pub joints: BTreeMap<String, f64>,
    #[serde(default)]
    pub unit: Unit,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct HeadIntent {
    #[serde(default)]
    pub pan: Option<f64>,
    #[serde(default)]
    pub tilt: Option<f64>,
    #[serde(default)]
    pub unit: Unit,
}

/// Base velocity in the robot frame: m/s forward, m/s left, rad/s counter-clockwise.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct BaseIntent {
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraInfo {
    pub id: String,
    pub device: String,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
}

/// The JSON line in front of every binary frame.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Default)]
pub struct FrameHeader {
    pub id: String,
    pub seq: u64,
    pub t_ns: u64,
    pub w: u32,
    pub h: u32,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn state_round_trips() {
        let mut arms = BTreeMap::new();
        arms.insert(
            "left".to_string(),
            vec![JointState {
                name: "shoulder_pan".into(),
                raw: 2100,
                deg: 1.2,
                norm: 3.4,
                goal_raw: Some(2101),
                load: -12,
                temp_c: Some(33),
            }],
        );
        let s = RobotState {
            t_ns: 5,
            seq: 1,
            mode: "enabled".into(),
            owner: Some("console".into()),
            fault: None,
            arms,
            head: vec![],
            base: BaseState {
                vx: 0.1,
                vy: 0.0,
                wz: -0.2,
                watchdog_ok: true,
            },
            bus: BTreeMap::new(),
        };
        let text = serde_json::to_string(&s).unwrap();
        let back: RobotState = serde_json::from_str(&text).unwrap();
        assert_eq!(s, back);
    }

    #[test]
    fn unit_is_lowercase_and_defaults_to_deg() {
        assert_eq!(serde_json::to_string(&Unit::Norm).unwrap(), "\"norm\"");
        let i: ArmIntent = serde_json::from_str(r#"{"arm":"left","joints":{"gripper":50.0}}"#).unwrap();
        assert_eq!(i.unit, Unit::Deg);
        assert_eq!(i.joints["gripper"], 50.0);
        let h: HeadIntent = serde_json::from_str(r#"{"pan":1.0}"#).unwrap();
        assert_eq!(h.tilt, None);
    }
}
