//! The runtime: one process that owns both buses and the cameras, and runs perception, the
//! coordinator, the policies and the safety layer at 30 Hz (docs/design/architecture.md).
//! microduck calls its equivalent `robotd`.
//!
//! Today it loads the config and stops. Stage 1 wires the bus threads and the control loop.

use std::path::PathBuf;

use anyhow::{Context, Result};
use clap::Parser;
use serde::Deserialize;
use xlerobot_bus::Safety;

#[derive(Parser, Debug)]
#[command(version, about = "XLeRobot runtime")]
struct Args {
    /// Runtime configuration (TOML).
    #[arg(long, default_value = "config/xlerobot.toml")]
    config: PathBuf,
    /// Run against the sim backend instead of the serial ports.
    #[arg(long)]
    sim: bool,
}

#[derive(Debug, Deserialize)]
struct Config {
    /// LeRobot calibration JSON for the whole robot.
    calibration: String,
    rate_hz: f64,
    #[serde(default)]
    safety: Safety,
    arms: std::collections::BTreeMap<String, ArmConfig>,
}

#[derive(Debug, Deserialize)]
struct ArmConfig {
    port: String,
    /// Key prefix in the calibration file: `left_arm_` or `right_arm_`.
    calib_prefix: String,
    /// Motor id that exists only on this bus, to catch swapped ttyACM ports (head 7 / wheel 9).
    bus_marker_id: u8,
    camera: String,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let text =
        std::fs::read_to_string(&args.config).with_context(|| format!("read {}", args.config.display()))?;
    let cfg: Config = toml::from_str(&text).context("parse config")?;
    println!(
        "config ok: {} arms at {} Hz, stop at {} C, calibration {}",
        cfg.arms.len(),
        cfg.rate_hz,
        cfg.safety.max_temp_c,
        cfg.calibration
    );
    for (name, arm) in &cfg.arms {
        println!(
            "  {name}: {} (marker id {}), camera {}, calib {}*",
            arm.port, arm.bus_marker_id, arm.camera, arm.calib_prefix
        );
    }
    anyhow::bail!(
        "the control loop is not implemented yet (Stage 1){}",
        if args.sim { " [sim]" } else { "" }
    );
}
