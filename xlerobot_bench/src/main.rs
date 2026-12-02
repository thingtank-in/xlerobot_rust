//! `xlerobot_bench`: the numbers behind the runtime choice.
//!
//! Stage 0 measures, on the Jetson Orin: sync-read rate on one bus and on both buses plus the
//! head, control-loop jitter at 30 Hz, CPU and memory. The same loop in LeRobot's Python and in
//! rustypot from Python are the comparison. rustypot's own figure is 126 to 340 Hz on a 6-motor
//! chain; the gravity-compensation project measured 1.16 ms per 6-motor state read here.
//!
//! Today: opens the port, pings the ids, times N sync reads. Jitter and the two-bus case come next.

use std::time::Instant;

use clap::Parser;
use xlerobot_bus::Bus;

#[derive(Parser, Debug)]
#[command(version, about = "Time sync reads on one STS3215 bus")]
struct Args {
    /// Serial port, e.g. /dev/ttyACM0.
    #[arg(long, default_value = "/dev/ttyACM0")]
    port: String,
    /// Motor ids to read, comma separated.
    #[arg(long, default_value = "1,2,3,4,5,6", value_delimiter = ',')]
    ids: Vec<u8>,
    /// Number of sync reads to time.
    #[arg(long, default_value_t = 500)]
    reads: u32,
}

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    let mut bus = Bus::open(&args.port)?;
    for &id in &args.ids {
        println!("ping {id}: {}", if bus.ping(id) { "ok" } else { "no reply" });
    }
    let t0 = Instant::now();
    let mut ok = 0u32;
    for _ in 0..args.reads {
        if bus.read_state(&args.ids).is_ok() {
            ok += 1;
        }
    }
    let dt = t0.elapsed().as_secs_f64();
    println!(
        "{} sync reads of {} motors in {:.3} s: {:.2} ms per read, {:.0} Hz, {} failed",
        args.reads,
        args.ids.len(),
        dt,
        1000.0 * dt / args.reads as f64,
        args.reads as f64 / dt,
        args.reads - ok
    );
    Ok(())
}
