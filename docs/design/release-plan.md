# Stages, gates and releases

The reusable part is the measured sim-to-real loop, not ping-pong: **measure** the robot, **sim** with those numbers,
**train**, **deploy** behind a declared observation contract, **gate** with the same test in sim and on hardware. Ping-pong
is the demo that uses every step. Each crate comes out of a stage, and is released when that stage's gate passes.

## Stages

Every stage has a sim step and a hardware gate. A gate that fails sends the work back to the sim step: use the real MCAP logs
to fix the sim, then retrain.

| Stage | Sim | Hardware gate |
|---|---|---|
| 0. Measure | Bus rates (`xlerobot_bench`), Rust camera capture, ONNX Runtime on the Jetson, ball restitution, servo step responses, backlash, head camera latency. | A feasibility note: do the numbers fit a 30 Hz loop with margin? |
| 1. Platform | GPU env port of the balancer, identified STS3215 model, retrain, runtime on the sim backend. | Both arms balance at least 4 min at the same time (today: 249 s / 245 s in Python) with no missed ticks at 30 Hz, logged to MCAP. |
| 2. Head camera | XLeRobot scene with head camera, URDF, 3D ball tracking, ballistic filter. | Same error limits as sim on the real robot; 20 hand drops and tosses with the ball never lost. |
| 3. Catch and balance | Bounce physics tuned to measured restitution; rule-based catcher, then RL. | 8 of 10 drops from 30 cm end balanced, each arm. |
| 4. One-arm juggling | Mirror-law baseline, then RL. | 20 bounces in a row, each arm, no motor over 65 C. |
| 5. Passing | Hitter aims at the other paddle; receiver catches or returns. | 10 passes in a row. |

The full task plan with the open questions is
[xlerobot_playground/docs/pingpong-plan.md](https://github.com/thingtank-in/xlerobot_playground/blob/main/docs/pingpong-plan.md).

## Crates and tools

| Crate / tool | Generic? | Stage | Novelty |
|---|---|---|---|
| `ballistic_tracker` | yes | 2 | High if no Rust crate exists (single-project pipelines only were found). |
| `sim_gate` | yes | 1 onward | High as a workflow; nothing similar found. |
| `policy_runner` | yes | 1 | Low alone: follows Exploy's ideas, kept small. |
| `xlerobot_bus` | mostly | 1 | Medium: the mixed-device bus and the safety layer for every policy. |
| `xlerobot_bench` | mostly | 0-1 | Low; supplies the numbers behind the runtime choice. |
| `servo_sysid` (Python, in xlerobot_rl) | yes | 0-1 | Low-medium: builds on `mujoco.sysid` or BAM; new parts are backlash, delay and DR ranges from the assembled arm. |
| `xlerobot_description` (URDF) | no | 2 | XLeRobot-specific. |
| `xlerobot_runtime` | no | 1-5 | The demo. |

Names were checked on crates.io and PyPI on 2026-12-02: all free.

## Rules that keep the crates reusable

- **No ping-pong words in generic crates.** The tracker says "object", "plane" and "crossing", not "ball" and "paddle".
- **Each generic crate works without the others.** `ballistic_tracker` needs only detections and camera poses. `sim_gate`
  needs only MCAP logs and a gate file.
- **Standard formats at the edges:** MCAP for logs, URDF for the robot, ONNX for policies, TOML for config.
- **Python bindings for the generic crates,** so LeRobot users can use them without writing Rust.
- **The training code stays separate.** `policy_runner` takes any ONNX file plus a contract, from Playground, mjlab, Isaac
  Lab or a hand-written PPO.
- **A ROS 2 bridge only on request.**
- **Each release ships with real data:** MCAP logs of the gate runs and the servo measurements, so others can check the
  sim-to-real claims.

## Release order

| Release | Gate that releases it | Who it helps |
|---|---|---|
| `servo_sysid` + STS3215 measurements, `xlerobot_bench` + its results | Stage 0 / Stage 1 sim | Every SO-101 and STS3215 user training in sim |
| `policy_runner`, `sim_gate`, `xlerobot_bus` | Stage 1 hardware | Anyone deploying RL policies on low-cost servo arms; XLeRobot users |
| `ballistic_tracker`, `xlerobot_description` | Stage 2 hardware | Catching, throwing, juggling and sports-robot projects; XLeRobot head-camera users |
| Bounce, juggle and pass envs, policies and MCAP logs | Stages 3-5 hardware | RL and sim-to-real researchers |
