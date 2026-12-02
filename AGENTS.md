# AGENTS.md

The XLeRobot runtime in Rust: one process, both STS3215 buses, three cameras, ONNX policies, a safety layer, 30 Hz. Built
on [rustypot](https://github.com/pollen-robotics/rustypot) in the pattern of
[microduck](https://github.com/pollen-robotics/microduck). Policies come from
[xlerobot_rl](https://github.com/thingtank-in/xlerobot_rl); tasks from
[xlerobot_playground](https://github.com/thingtank-in/xlerobot_playground).

## Commands

```bash
cargo test --workspace                                        # all tests, no hardware
cargo fmt --all -- --check && RUSTFLAGS="-D warnings" cargo clippy --workspace --all-targets
cargo run -p xlerobot_runtime -- --config config/xlerobot.toml # loads config, then stops (Stage 1 adds the loop)
cargo run -p sim_gate -- gate.toml --sim a.mcap --real b.mcap  # prints the gate, evaluation not written yet
cargo run -p xlerobot_bench -- --port /dev/ttyACM0             # on the robot only
```

## Repo map

- `xlerobot_runtime/src/main.rs`: the binary and its `Config` (TOML). Start here to see what exists.
- `xlerobot_bus/src/servo.rs`: STS3215 registers, sync read/write through rustypot. `calib.rs`: LeRobot calibration JSON
  and raw/degree mapping. `safety.rs`: the limits.
- `xlerobot_robot/src/lib.rs`: the `Robot` trait both backends implement; `EchoRobot` for tests.
- `policy_runner/src/lib.rs`: `PolicyContract`, shared with xlerobot_rl's export.
- `sim_gate/src/lib.rs`: `GateSpec`, what "pass" means per stage.
- `ballistic_tracker/src/lib.rs`: `State::crossing_down`, the prediction the filter will use.
- `coordinator/src/lib.rs`: `ArmMode` and its transitions.
- `docs/design/architecture.md`: threads, data flow, why no ROS 2. `docs/design/release-plan.md`: stages, gates, which
  crate ships when. `docs/robot/xlerobot.md`: ports, ids, cameras, servo facts.

## Rules

- Read `CLAUDE.md` first: the five things that are easy to get backwards.
- Every crate's `lib.rs` opens with what it does, its inputs and outputs, and the stage that fills it in. Keep that true.
- A new limit, default or constant cites its measurement.
- Generic crates (`ballistic_tracker`, `policy_runner`, `sim_gate`) never mention balls, paddles or XLeRobot.
