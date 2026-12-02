# Contributing

For working on the runtime itself. To run a robot, see the [README](README.md).

## Building and testing

Needs stable Rust 1.85 or newer (edition 2024). The robot is aarch64 Linux (Jetson Orin, JetPack 6); you develop on x86_64
Linux or macOS.

```bash
cargo test --workspace
```

No hardware, no network, no C libraries: `serialport` is built without its `libudev` feature, so nothing outside the
Rust toolchain is needed. If it passes, your checkout is sound.

Before a pull request, run what CI runs:

```bash
cargo fmt --all -- --check
RUSTFLAGS="-D warnings" cargo clippy --workspace --all-targets
cargo test --workspace
```

Cross-check for the board (CI does this on every push). A `cargo check` needs only the target; a real build also needs
the linker named in `.cargo/config.toml`:

```bash
rustup target add aarch64-unknown-linux-gnu
cargo check --workspace --target aarch64-unknown-linux-gnu
sudo apt-get install -y gcc-aarch64-linux-gnu && cargo build --release --target aarch64-unknown-linux-gnu
```

## The layout

```
the runtime
  xlerobot_runtime/   the binary: config, bus threads, camera threads, the 30 Hz loop, MCAP log

the libraries it drives: no threads started, no sockets opened
  xlerobot_robot/     the Robot trait, real or simulated
  xlerobot_bus/       servo.rs (rustypot transport) · calib.rs (LeRobot JSON) · safety.rs (limits)
  xlerobot_camera/    V4L2 capture
  ball_perception/    detector + estimator, port of the Python ones
  ballistic_tracker/  generic: Kalman with gravity, plane crossings
  xlerobot_kinematics/ URDF FK, camera and paddle poses, IK
  policy_runner/      generic: ONNX behind a contract (the contract xlerobot_rl writes)
  sim_gate/           generic: gate file vs MCAP logs
  coordinator/        per-arm state machine, policy choice
  sim_backend/        Robot over a Unix socket to MuJoCo

the tools
  xlerobot_bench/     bus rate and jitter on the Jetson

config/               xlerobot.toml: ports, ids, cameras, safety limits
docs/                 design/ (how it works) · robot/ (the hardware facts)
```

## Conventions

- **The safety layer has the final say.** No crate writes to a bus except `xlerobot_bus`, and every goal goes through
  `Safety` first. A policy cannot bypass it.
- **The loop never waits.** Bus and camera threads fill last-value caches; the loop reads the newest values.
- **Generic crates stay generic.** `ballistic_tracker`, `policy_runner` and `sim_gate` say "object", "plane", "policy", never
  "ball" or "paddle", and depend on no `xlerobot_*` crate.
- **Contracts are shared with `xlerobot_rl`.** `policy_runner::PolicyContract` and `xlerobot_rl.export.write_contract` must
  agree field for field. Change both, and the tests in both repos.
- **Numbers come from the robot.** A limit or a default in code cites where it was measured (`docs/robot/xlerobot.md` or an
  MCAP log).
- **Docs own mechanisms.** `docs/README.md` says which page owns what. A mechanism is explained once; everywhere else links.

## Releasing

Crates are released when the stage that fills them in passes its hardware gate, with the gate's MCAP logs attached:
[docs/design/release-plan.md](docs/design/release-plan.md).
