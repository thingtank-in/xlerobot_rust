//! The runtime: one process that owns both buses and the cameras, serves the socket every client
//! uses, and (Stage 1) runs the policies at 30 Hz. microduck calls its equivalent `robotd`.
//!
//! Today: both bus threads, the socket API (state, health, claim, enable, arm, head, base, stop,
//! home, release), cameras as soon as `xlerobot_camera` capture lands. The policy loop is next.

mod api;
mod cams;
mod robot;

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use anyhow::{Context, Result};
use clap::Parser;
use serde::Deserialize;
use xlerobot_bus::Safety;
use xlerobot_ipc::server::Server;

#[derive(Parser, Debug)]
#[command(version, about = "XLeRobot runtime")]
struct Args {
    /// Runtime configuration (TOML).
    #[arg(long, default_value = "config/xlerobot.toml")]
    config: PathBuf,
    /// Unix socket to serve. Default: /run/xlerobot/robotd.sock if writable, else ~/.xlerobot/robotd.sock.
    #[arg(long)]
    socket: Option<PathBuf>,
    /// Run against the sim backend instead of the serial ports.
    #[arg(long)]
    sim: bool,
}

#[derive(Debug, Deserialize)]
pub struct Config {
    /// LeRobot calibration JSON for the whole robot.
    pub calibration: String,
    pub rate_hz: f64,
    #[serde(default)]
    pub safety: Safety,
    pub arms: BTreeMap<String, ArmConfig>,
    /// Home pose per joint, degrees (gripper: percent). Missing joints go to 0.
    #[serde(default)]
    pub home_deg: BTreeMap<String, f64>,
    #[serde(default)]
    pub cameras: BTreeMap<String, CameraEntry>,
}

#[derive(Debug, Deserialize)]
pub struct ArmConfig {
    pub port: String,
    /// Key prefix in the calibration file: `left_arm_` or `right_arm_`.
    pub calib_prefix: String,
    /// Other device prefixes on this bus: `head_` on the left, `base_` on the right.
    #[serde(default)]
    pub also: Vec<String>,
    /// Motor id that exists only on this bus, to catch swapped ttyACM ports (head 7 / wheel 9).
    pub bus_marker_id: u8,
}

#[derive(Debug, Clone, Deserialize)]
pub struct CameraEntry {
    pub device: String,
    #[serde(default = "d640")]
    pub width: u32,
    #[serde(default = "d480")]
    pub height: u32,
    #[serde(default = "d30")]
    pub fps: u32,
}
fn d640() -> u32 {
    640
}
fn d480() -> u32 {
    480
}
fn d30() -> u32 {
    30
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
    if args.sim {
        anyhow::bail!("the sim backend is not wired yet (Stage 1)");
    }
    let robot = Arc::new(robot::Robot::start(&cfg)?);
    let cameras = cams::open_all(&cfg.cameras);
    let api = Arc::new(api::Api {
        robot,
        cameras: Mutex::new(cameras),
    });
    let path = args.socket.unwrap_or_else(xlerobot_ipc::default_socket_path);
    let server = Server::bind(&path)?;
    println!("serving {}", server.path().display());
    server.serve(api)
}
