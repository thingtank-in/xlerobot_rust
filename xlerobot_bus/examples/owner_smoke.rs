//! Start a bus owner on one port, print its snapshot for a few seconds. With `--enable` the
//! motors hold their present position for the duration (torque on), then release.
//! `cargo run --release -p xlerobot_bus --example owner_smoke -- --port /dev/ttyACM0 --prefix left_arm_,head_ --marker 7`

use std::time::{Duration, Instant};

use xlerobot_bus::calib::load_lerobot_calibration;
use xlerobot_bus::{BusOwner, Motor, Safety};

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let get = |k: &str, d: &str| {
        args.iter()
            .position(|a| a == k)
            .and_then(|i| args.get(i + 1))
            .cloned()
            .unwrap_or_else(|| d.to_string())
    };
    let port = get("--port", "/dev/ttyACM0");
    let prefixes = get("--prefix", "left_arm_,head_");
    let marker: u8 = get("--marker", "7").parse()?;
    let seconds: u64 = get("--seconds", "3").parse()?;
    let enable = args.iter().any(|a| a == "--enable");
    let home = std::env::var("HOME")?;
    let path = format!("{home}/.cache/huggingface/lerobot/calibration/robots/xlerobot/xlerobot_3wheel.json");
    let all = load_lerobot_calibration(std::path::Path::new(&path), "")?;
    let mut motors = Vec::new();
    for p in prefixes.split(',') {
        for (name, c) in &all {
            if name.starts_with(p) {
                motors.push(Motor::from_calib(name, c));
            }
        }
    }
    let owner = BusOwner::start(&port, motors, Safety::default(), marker)?;
    if enable {
        owner.enable(true);
    }
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_secs(seconds) {
        std::thread::sleep(Duration::from_millis(500));
        let s = owner.snapshot();
        println!(
            "seq {} mode {:?} rate {:.0} Hz errors {} fault {:?}",
            s.seq, s.mode, s.rate_hz, s.errors, s.fault
        );
        for (m, j) in owner.motors.iter().zip(&s.joints) {
            println!(
                "  {:<24} raw {:>5} norm {:>7.1} deg {:>7.1} load {:>5} temp {:?} goal {:?}",
                m.name,
                j.raw,
                m.norm(j.raw),
                m.calib.raw_to_deg(j.raw),
                j.load,
                j.temp_c,
                j.goal_raw
            );
        }
    }
    if enable {
        owner.enable(false);
        std::thread::sleep(Duration::from_millis(200));
    }
    Ok(())
}
