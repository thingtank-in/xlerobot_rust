//! ONNX policies behind a contract.
//!
//! A policy file on its own says nothing about what its inputs mean. The contract next to it
//! (`<policy>.toml`) does: each input's source, scale and units, how many past actions are
//! stacked, the control rate, and the delay range the policy was trained with. The runner builds
//! the observation from the runtime's caches, refuses a model whose contract does not match its
//! graph, and reports when data arrives later than the trained delay.
//!
//! The contract is written by `xlerobot_rl`'s export (`xlerobot_rl.export.write_contract`) and
//! read here; the two must agree field for field, which is what the tests in both repos pin.
//! Prior art: Exploy (RAI Institute) and microduck-playground's `onnx_policy_contract.py`.
//!
//! Inference uses ONNX Runtime through the `ort` crate on the Jetson (aarch64, CPU). The
//! dependency is added in Stage 0, once the runtime version on the board is pinned; today this
//! crate holds the contract only.

use std::path::Path;

use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};

/// Where one observation input comes from.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct InputSpec {
    /// A name the runtime knows: `joint_pos`, `joint_vel`, `ball_uv`, `ball_vel`, `last_action`, ...
    pub source: String,
    /// Number of values this input contributes.
    pub size: usize,
    /// `obs = (raw - offset) * scale`, applied elementwise. The normalizer is baked into the ONNX
    /// graph on export, so these are usually 1 and 0; they exist for inputs the graph cannot see.
    #[serde(default = "one")]
    pub scale: f64,
    #[serde(default)]
    pub offset: f64,
    /// Units of the raw value, for the report only.
    #[serde(default)]
    pub units: String,
}

fn one() -> f64 {
    1.0
}

/// The contract for one policy file.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PolicyContract {
    /// Contract schema version. Bump when a field changes meaning.
    pub schema: u32,
    pub name: String,
    /// Control rate the policy was trained at.
    pub rate_hz: f64,
    /// Number of past actions stacked into the observation.
    pub action_history: usize,
    /// Extra delay, in control frames, the policy was trained to tolerate (inclusive range).
    pub trained_delay_frames: [u32; 2],
    pub inputs: Vec<InputSpec>,
    /// Names of the outputs, in order. Position targets in LeRobot degrees unless stated.
    pub outputs: Vec<String>,
}

impl PolicyContract {
    pub fn observation_size(&self) -> usize {
        self.inputs.iter().map(|i| i.size).sum()
    }

    pub fn from_toml(text: &str) -> Result<Self> {
        toml::from_str(text).context("parse policy contract")
    }

    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| format!("read {}", path.display()))?;
        Self::from_toml(&text)
    }

    pub fn to_toml(&self) -> Result<String> {
        toml::to_string_pretty(self).context("serialize policy contract")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contract_round_trips_and_sums_inputs() {
        let c = PolicyContract {
            schema: 1,
            name: "balance".into(),
            rate_hz: 30.0,
            action_history: 2,
            trained_delay_frames: [0, 4],
            inputs: vec![
                InputSpec {
                    source: "ball_uv".into(),
                    size: 2,
                    scale: 1.0,
                    offset: 0.0,
                    units: "m".into(),
                },
                InputSpec {
                    source: "joint_pos".into(),
                    size: 5,
                    scale: 1.0,
                    offset: 0.0,
                    units: "deg".into(),
                },
            ],
            outputs: vec!["shoulder_lift".into(), "wrist_flex".into()],
        };
        let back = PolicyContract::from_toml(&c.to_toml().unwrap()).unwrap();
        assert_eq!(c, back);
        assert_eq!(c.observation_size(), 7);
    }
}
