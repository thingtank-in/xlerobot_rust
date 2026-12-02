//! The limits every policy goes through. The bus thread applies them to every goal, so the
//! balancer, catcher, juggler and passer all get the same protection, and a policy bug cannot
//! drive an arm into the cart.
//!
//! Numbers come from what the Python runtime learned on XLeRobot (docs/robot/xlerobot.md): the
//! left shoulder reached 71 C holding a pose and tripped its cut-out, so 65 C stops a run; a
//! joint that cannot reach home within 5 deg means a blocked arm or a motor without torque.
//!
//! Stage 0: configuration only. Stage 1 adds the check that runs every tick.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Safety {
    /// Stop the run when any motor reaches this temperature (C).
    pub max_temp_c: u8,
    /// Refuse a goal further than this from the current position (deg): a jump means a bad policy
    /// output or a wrong frame.
    pub max_step_deg: f64,
    /// Refuse to start when a joint cannot reach its home pose within this (deg).
    pub home_tolerance_deg: f64,
    /// Keep goals this far inside the calibrated range (deg).
    pub limit_margin_deg: f64,
    /// Below this supply voltage (V), hold and report.
    pub min_voltage_v: f64,
    /// Consecutive bus errors before the arm is held in place.
    pub max_comm_errors: u32,
}

impl Default for Safety {
    fn default() -> Self {
        Self {
            max_temp_c: 65,
            max_step_deg: 15.0,
            home_tolerance_deg: 5.0,
            limit_margin_deg: 6.0,
            min_voltage_v: 10.5,
            max_comm_errors: 5,
        }
    }
}

impl Safety {
    /// Clamp a goal (deg) into the calibrated range minus the margin.
    pub fn clamp_to_range(&self, goal_deg: f64, range_deg: (f64, f64)) -> f64 {
        let (lo, hi) = range_deg;
        goal_deg.clamp(lo + self.limit_margin_deg, hi - self.limit_margin_deg)
    }

    pub fn temperature_ok(&self, temp_c: u8) -> bool {
        temp_c < self.max_temp_c
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_round_trip_through_toml() {
        let s = Safety::default();
        let text = toml::to_string(&s).unwrap();
        let back: Safety = toml::from_str(&text).unwrap();
        assert_eq!(s, back);
        let partial: Safety = toml::from_str("max_temp_c = 60\n").unwrap();
        assert_eq!(partial.max_temp_c, 60);
        assert_eq!(partial.home_tolerance_deg, 5.0);
    }

    #[test]
    fn clamp_keeps_margin() {
        let s = Safety::default();
        assert_eq!(s.clamp_to_range(200.0, (-90.0, 90.0)), 84.0);
        assert_eq!(s.clamp_to_range(-200.0, (-90.0, 90.0)), -84.0);
        assert!(s.temperature_ok(64));
        assert!(!s.temperature_ok(65));
    }
}
