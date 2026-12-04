//! A small command-line client for the runtime socket: what every other client does, by hand.
//!
//! ```text
//! robotctl state                  # one RobotState as JSON
//! robotctl health
//! robotctl watch --hz 5 --seconds 3
//! robotctl stop                   # freeze goals, zero the base (no claim needed)
//! robotctl release                # claim, torque off everywhere, base zeroed: the clean shutdown
//! robotctl enable --on / --off    # claim, torque on (hold here) or off
//! robotctl call robot.claim '{"name":"me"}'   # any method with raw JSON params
//! robotctl session < script.txt  # one "method params" per line on ONE connection, so a claim
//!                                # holds; "sleep 0.5" waits; the connection closes at EOF
//! ```

use std::time::{Duration, Instant};

use anyhow::Result;
use clap::{Parser, Subcommand};
use xlerobot_ipc::Client;

#[derive(Parser)]
#[command(about = "Talk to the xlerobot runtime socket")]
struct Args {
    #[arg(long)]
    socket: Option<std::path::PathBuf>,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    State,
    Health,
    Watch {
        #[arg(long, default_value_t = 5.0)]
        hz: f64,
        #[arg(long, default_value_t = 3.0)]
        seconds: f64,
    },
    Call {
        method: String,
        #[arg(default_value = "{}")]
        params: String,
    },
    Session,
    /// `robot.stop`: goals frozen at the present position, base zeroed. Works without a claim.
    Stop,
    /// Claim, then `robot.release`: motion stopped, torque off on every joint. The arms go slack.
    Release,
    /// Claim, then `robot.enable`: torque on (joints hold where they are) or off.
    Enable {
        #[arg(long, conflicts_with = "off")]
        on: bool,
        #[arg(long)]
        off: bool,
    },
    /// Pull frames from one camera and report the rate and size.
    Frames {
        #[arg(long, default_value = "head")]
        id: String,
        #[arg(long, default_value_t = 30.0)]
        fps: f64,
        #[arg(long, default_value_t = 3.0)]
        seconds: f64,
        /// Save the last frame here.
        #[arg(long)]
        save: Option<std::path::PathBuf>,
    },
}

/// Take the runtime for this connection, or say who has it.
fn claim(c: &mut Client) -> Result<()> {
    let r = c.claim("robotctl")?;
    if r.get("ok") != Some(&serde_json::Value::Bool(true)) {
        anyhow::bail!(
            "runtime is held by {}; stop that client first (robot.stop still works from here)",
            r.get("owner").and_then(|v| v.as_str()).unwrap_or("someone")
        );
    }
    Ok(())
}

fn main() -> Result<()> {
    let args = Args::parse();
    let path = args.socket.unwrap_or_else(xlerobot_ipc::default_socket_path);
    let mut c = Client::connect(&path)?;
    match args.cmd {
        Cmd::State => println!("{}", serde_json::to_string_pretty(&c.state()?)?),
        Cmd::Health => println!("{}", serde_json::to_string_pretty(&c.health()?)?),
        Cmd::Watch { hz, seconds } => {
            c.subscribe(hz)?;
            let until = Instant::now() + Duration::from_secs_f64(seconds);
            while Instant::now() < until {
                if let Some(n) = c.next_notification(Duration::from_secs(1))? {
                    let s: xlerobot_ipc::RobotState = serde_json::from_value(n.params)?;
                    let joints: Vec<String> = s
                        .arms
                        .values()
                        .flatten()
                        .chain(s.head.iter())
                        .map(|j| format!("{}={:.1}", j.name.trim_start_matches(|c: char| c != '_'), j.deg))
                        .collect();
                    println!("seq {} {} {}", s.seq, s.mode, joints.join(" "));
                }
            }
        }
        Cmd::Call { method, params } => {
            let v: serde_json::Value = serde_json::from_str(&params)?;
            println!("{}", serde_json::to_string_pretty(&c.call(&method, v)?)?);
        }
        Cmd::Stop => {
            c.stop()?;
            println!("stopped");
        }
        Cmd::Release => {
            claim(&mut c)?;
            c.release()?;
            println!("released: torque off everywhere");
        }
        Cmd::Enable { on, off } => {
            if on == off {
                anyhow::bail!("say --on or --off");
            }
            claim(&mut c)?;
            c.enable(on)?;
            println!("torque {}", if on { "on" } else { "off" });
        }
        Cmd::Frames {
            id,
            fps,
            seconds,
            save,
        } => {
            let mut stream = c.into_frame_stream(&id, fps)?;
            stream.set_timeout(Some(Duration::from_secs(3)))?;
            let start = Instant::now();
            let (mut n, mut bytes, mut last) = (0u64, 0usize, Vec::new());
            while start.elapsed().as_secs_f64() < seconds {
                let (h, jpeg) = stream.next_frame()?;
                if jpeg.is_empty() {
                    println!("keepalive (no frame from {})", h.id);
                    continue;
                }
                n += 1;
                bytes += jpeg.len();
                last = jpeg;
                if n == 1 {
                    println!("first frame: {}x{} seq {} {} bytes", h.w, h.h, h.seq, last.len());
                }
            }
            let dt = start.elapsed().as_secs_f64();
            println!(
                "{n} frames in {dt:.1} s = {:.1} fps, mean {} bytes",
                n as f64 / dt,
                bytes / n.max(1) as usize
            );
            if let Some(p) = save {
                std::fs::write(&p, &last)?;
                println!("saved {}", p.display());
            }
        }
        Cmd::Session => {
            for line in std::io::stdin().lines() {
                let line = line?;
                let line = line.trim();
                if line.is_empty() || line.starts_with('#') {
                    continue;
                }
                let (method, params) = line.split_once(' ').unwrap_or((line, "{}"));
                if method == "sleep" {
                    std::thread::sleep(Duration::from_secs_f64(params.trim().parse()?));
                    continue;
                }
                let v: serde_json::Value = serde_json::from_str(params.trim())?;
                match c.call(method, v) {
                    Ok(r) => println!("{method}: {r}"),
                    Err(e) => println!("{method}: ERROR {e}"),
                }
            }
        }
    }
    Ok(())
}
