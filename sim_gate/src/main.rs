//! `sim_gate <gate.toml> --sim <run.mcap> --real <run.mcap>`: not implemented yet. The schema is
//! in the library; the MCAP reader comes with the runtime's logger (Stage 1).

use std::path::PathBuf;

use clap::Parser;

#[derive(Parser, Debug)]
#[command(version, about = "Run a gate file against sim and robot MCAP logs")]
struct Args {
    /// The gate file (TOML).
    gate: PathBuf,
    /// MCAP log of the run on the sim backend.
    #[arg(long)]
    sim: Option<PathBuf>,
    /// MCAP log of the run on the robot.
    #[arg(long)]
    real: Option<PathBuf>,
}

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    let text = std::fs::read_to_string(&args.gate)?;
    let gate: sim_gate::GateSpec = toml::from_str(&text)?;
    println!(
        "gate '{}' for stage {}: {} checks",
        gate.name,
        gate.stage,
        gate.checks.len()
    );
    for c in &gate.checks {
        println!("  {:<16} min={:?} max={:?}", c.metric, c.min, c.max);
    }
    anyhow::bail!("MCAP evaluation is not implemented yet (Stage 1)");
}
