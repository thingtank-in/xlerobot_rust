<h1 align="center">xlerobot_rust</h1>

<p align="center">
  <em>One Rust process runs the XLeRobot: both servo buses, the cameras, the policies and the safety layer. No ROS 2.</em>
</p>

<p align="center">
  <a href="docs/design/architecture.md">How it works</a> ·
  <a href="https://github.com/thingtank-in/xlerobot_rl">Training the policies</a> ·
  <a href="https://github.com/thingtank-in/xlerobot_playground">Experiments</a> ·
  <a href="https://github.com/pollen-robotics/rustypot">rustypot</a> ·
  <a href="CONTRIBUTING.md">Contributing</a>
</p>

<p align="center">
  <a href="https://github.com/thingtank-in/xlerobot_rust/actions/workflows/ci.yml"><img src="https://github.com/thingtank-in/xlerobot_rust/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
</p>

---

**This repo is the robot's runtime.** An [XLeRobot](https://github.com/Vector-Wangel/XLeRobot) has two SO-101 arms, a
pan/tilt head and a wheeled base: 17 Feetech STS3215 servos on two serial ports, three USB cameras, a Jetson Orin. One
process owns all of it and runs a 30 Hz loop: read the buses and the cameras into last-value caches, run perception,
pick a policy per arm, run it (ONNX), pass the goals through the safety layer, write the buses, log everything to MCAP.

The policies are trained next door, in **[xlerobot_rl](https://github.com/thingtank-in/xlerobot_rl)**: MuJoCo, PPO, the
sim-to-real recipe and the ONNX export this runtime loads. Tasks, experiments and hardware add-ons live in
**[xlerobot_playground](https://github.com/thingtank-in/xlerobot_playground)**.

The pattern is [microduck](https://github.com/pollen-robotics/microduck)'s: one daemon owns the bus, a safety layer has the
final say, threads share last-value caches, policies are swapped behind a fixed observation contract. The servo transport is
[rustypot](https://github.com/pollen-robotics/rustypot), the same crate LeRobot uses, so calibration files and register
handling match the Python stack.

## Status

**Stage 1 in progress.** `xlerobot_runtime` owns both buses (198 Hz each on the Orin) and the three cameras and serves the
socket API from `xlerobot_ipc` (state, health, claim, enable, arm, head, base, stop, home, release, camera streams); verified
on the robot 2026-12-04. The 30 Hz policy loop and MCAP logging are not written yet. The current working robot software
for the ball task is Python:
[xlerobot-pingpong-balance](https://github.com/PrinceP/xlerobot-pingpong-balance) (both arms balancing a ping-pong ball
for 4 minutes) and [xlerobot-gravity-compensation](https://github.com/PrinceP/xlerobot-gravity-compensation) (Rust, one
arm at a time, already on rustypot). The stages and their gates are in
[docs/design/release-plan.md](docs/design/release-plan.md).

## The crates

| Crate | Job | Stage |
|---|---|---|
| `xlerobot_robot` | The `Robot` trait: what the loop reads and writes, real or simulated. | 1 |
| `xlerobot_bus` | One owner per port (arm + head, arm + wheels). rustypot transport, LeRobot calibration mapping, safety limits. | 1 |
| `xlerobot_camera` | V4L2 capture with timestamps: MJPG pass-through, buffer 2, cameras picked by USB path, one thread each. | 1 |
| `ball_perception` | Ball detector and estimator, a port of the Python balancer's; must match it frame by frame. | 1 |
| `ballistic_tracker` | Kalman filter with gravity: detections in, predicted plane crossing out. Generic. | 2 |
| `xlerobot_kinematics` | URDF forward kinematics, camera and paddle poses, IK for the catcher. | 2 |
| `policy_runner` | ONNX policy behind a contract: input sources, scaling, rate, trained delay. Generic. | 1 |
| `sim_gate` | A gate file against MCAP logs from sim and robot; sim-vs-real report. Generic. | 1 |
| `coordinator` | Per-arm state machine, ball ownership, policy choice, head aim. | 3 |
| `sim_backend` | `Robot` over a Unix socket to a MuJoCo process, so the runtime runs unchanged in sim. | 1 |
| `xlerobot_bench` | Bus rate and loop jitter on the Jetson; the numbers behind the design. | 0 |
| `xlerobot_ipc` | The runtime's socket protocol: JSON-RPC 2.0 lines plus a binary JPEG stream; types, framing, client, server. `examples/robotctl.rs` drives it by hand. | 1 |
| `xlerobot_runtime` | The binary: config, buses, cameras, the socket API, loop, logging. | 1 |

The generic crates use no robot- or sport-specific words and build without the `xlerobot_*` ones, so they can be released on
their own with Python bindings. Standard formats at the edges: MCAP for logs, URDF for the robot, ONNX for policies, TOML for
config.

## Build

```bash
cargo test --workspace                 # no hardware needed
cargo run -p xlerobot_runtime -- --config config/xlerobot.toml
cargo run -p xlerobot_bench -- --port /dev/ttyACM0 --ids 1,2,3,4,5,6   # on the robot
```

The robot is aarch64: see `.cargo/config.toml` for the cross build.

## Licence

Apache-2.0. The bus transport and calibration code started in
[xlerobot-gravity-compensation](https://github.com/PrinceP/xlerobot-gravity-compensation) (Apache-2.0).
