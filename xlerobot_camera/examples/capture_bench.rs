//! Open several cameras at once and report the frame rate each one actually delivers.
//!
//! cargo run --release -p xlerobot_camera --example capture_bench -- \
//!   --device /dev/v4l/by-path/...2.1... --device ... --seconds 15 --save /tmp/capbench

use std::path::PathBuf;
use std::time::{Duration, Instant};

use clap::Parser;
use xlerobot_camera::{Camera, CameraConfig};

#[derive(Parser)]
struct Args {
    /// A /dev/v4l/by-path device; repeat for several cameras.
    #[arg(long = "device", required = true)]
    devices: Vec<String>,
    #[arg(long, default_value_t = 10)]
    seconds: u64,
    #[arg(long, default_value_t = 2)]
    buffers: u32,
    /// Size per device as WxH, in --device order; the last value repeats.
    #[arg(long = "size", default_values_t = ["640x480".to_string()])]
    sizes: Vec<String>,
    /// Frames per second per device, in --device order; the last value repeats.
    #[arg(long = "fps", default_values_t = [30u32])]
    fps: Vec<u32>,
    /// Write the last frame of each camera here as <name>.jpg.
    #[arg(long)]
    save: Option<PathBuf>,
}

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    let mut cams = Vec::new();
    for (i, d) in args.devices.iter().enumerate() {
        let mut c = CameraConfig::innomaker(&format!("cam{i}"), d);
        c.buffers = args.buffers;
        c.fps = *args.fps.get(i).unwrap_or(args.fps.last().unwrap());
        let size = args.sizes.get(i).unwrap_or(args.sizes.last().unwrap());
        let (w, h) = size
            .split_once('x')
            .ok_or_else(|| anyhow::anyhow!("size must be WxH"))?;
        c.width = w.parse()?;
        c.height = h.parse()?;
        cams.push(Camera::open(c)?);
    }
    let t0 = Instant::now();
    let mut gaps: Vec<Vec<f64>> = vec![Vec::new(); cams.len()];
    let mut last_stamp: Vec<Option<Instant>> = vec![None; cams.len()];
    let mut last_seq: Vec<u64> = vec![0; cams.len()];
    let mut next_report = t0 + Duration::from_secs(1);
    while t0.elapsed() < Duration::from_secs(args.seconds) {
        for (i, cam) in cams.iter().enumerate() {
            if let Some(f) = cam.wait_next(last_seq[i], Duration::from_millis(5)) {
                if let Some(prev) = last_stamp[i] {
                    gaps[i].push((f.stamp - prev).as_secs_f64() * 1000.0);
                }
                last_stamp[i] = Some(f.stamp);
                last_seq[i] = f.seq;
            }
        }
        if Instant::now() >= next_report {
            next_report += Duration::from_secs(1);
            let line: Vec<String> = cams
                .iter()
                .map(|c| format!("{} {:.0} fps", c.name(), c.stats().fps))
                .collect();
            println!("{:4.0} s  {}", t0.elapsed().as_secs_f64(), line.join("  "));
        }
    }
    let elapsed = t0.elapsed().as_secs_f64();
    println!(
        "\n{:<6} {:>7} {:>6} {:>6} {:>9} {:>9}  device",
        "camera", "frames", "fps", "errors", "gap mean", "gap max"
    );
    for (i, cam) in cams.iter().enumerate() {
        let s = cam.stats();
        let (mean, max) = if gaps[i].is_empty() {
            (0.0, 0.0)
        } else {
            (
                gaps[i].iter().sum::<f64>() / gaps[i].len() as f64,
                gaps[i].iter().cloned().fold(0.0, f64::max),
            )
        };
        println!(
            "{:<6} {:>7} {:>6.1} {:>6} {:>7.1}ms {:>7.1}ms  {}",
            cam.name(),
            s.frames,
            s.frames as f64 / elapsed,
            s.errors,
            mean,
            max,
            cam.config().device
        );
        if let Some(e) = s.last_error {
            println!("       last error: {e}");
        }
        if let Some(dir) = &args.save
            && let Some(f) = cam.latest()
        {
            std::fs::create_dir_all(dir)?;
            std::fs::write(dir.join(format!("{}.jpg", cam.name())), &*f.jpeg)?;
        }
    }
    Ok(())
}
