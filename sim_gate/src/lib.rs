//! Gates: the same test in sim and on hardware.
//!
//! A gate file says what "pass" means for one stage, for example balance for at least 240 s,
//! no missed ticks, peak motor temperature under 65 C. `sim_gate` runs it against the MCAP log
//! of a run on the sim backend and then against the log of the same run on the robot, and
//! writes a report with the numbers side by side: latency, estimate noise, tracking error.
//! A stage is released only when both pass (docs/design/release-plan.md).
//!
//! It depends only on MCAP logs and a gate file, so it works for any robot that logs the same
//! channels. Status: Stage 1 crate, the gate schema only; MCAP reading comes with the runtime's
//! logger.

use serde::{Deserialize, Serialize};

/// One check: a named metric compared with a threshold.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Check {
    /// A metric the report computes from the log: `balance_s`, `missed_ticks`, `peak_temp_c`, ...
    pub metric: String,
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
}

impl Check {
    pub fn passes(&self, value: f64) -> bool {
        self.min.is_none_or(|m| value >= m) && self.max.is_none_or(|m| value <= m)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GateSpec {
    pub name: String,
    /// Which stage this gate releases (docs/design/release-plan.md).
    pub stage: u32,
    pub checks: Vec<Check>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage_1_gate_parses_and_checks() {
        let text = r#"
            name = "stage-1-balance"
            stage = 1
            [[checks]]
            metric = "balance_s"
            min = 240.0
            [[checks]]
            metric = "missed_ticks"
            max = 0
            [[checks]]
            metric = "peak_temp_c"
            max = 65
        "#;
        let g: GateSpec = toml::from_str(text).unwrap();
        assert_eq!(g.checks.len(), 3);
        assert!(g.checks[0].passes(249.0));
        assert!(!g.checks[0].passes(200.0));
        assert!(g.checks[1].passes(0.0));
        assert!(!g.checks[2].passes(71.0));
    }
}
