# Runtime design: one Rust process, no ROS 2

Status: design, as of 2026-12-02. The crates exist as scaffolds; the loop is Stage 1.

## Why no ROS 2

The task is one robot, one computer and a 30 Hz loop with a tight delay budget (the balancer is trained for 0-4 frames of
extra delay, 0-133 ms; hitting needs tighter still). ROS 2 would mainly give transforms, logging, a viewer and an easy sim
swap, and each has a small Rust replacement (table below). What ROS 2 would cost here:

- a ROS distro tied to the Jetson's Ubuntu version, and system Python next to the conda Python 3.12 the robot uses now
- topic delay and jitter between nodes, inside a 133 ms budget
- a C++ ros2_control layer for its standard interfaces, or rclrs / r2r maturity checks for a Rust node
- more moving parts to debug when a run fails

microduck shows the same kind of runtime working in Rust with no framework. A thin ROS 2 bridge can be added later if users
ask for one; nothing in this design blocks it.

## What ROS 2 would have given, and the replacement

| ROS 2 feature | Replacement in the Rust runtime |
|---|---|
| TF2 + URDF + `robot_state_publisher` | Forward kinematics from the URDF with the [`k`](https://docs.rs/k) crate (`xlerobot_kinematics`). The head-camera pose in each arm's frame is computed from the head joint angles cached at each frame's timestamp. |
| rosbag2 / MCAP logs | MCAP files written directly from Rust; Foxglove opens them. |
| RViz / Foxglove live view | A live viewer fed from the runtime (Rerun or Foxglove's WebSocket protocol). Pick one in Stage 0. |
| Lifecycle nodes | The coordinator's state machine per arm: idle, armed, control, hold. |
| ROS parameters | A TOML config file plus CLI flags, and a small control socket for changes while running (microduck uses JSON-RPC on a Unix socket). |
| A `mujoco_sim` node with the same topics | The `Robot` trait with two backends: real (buses + cameras) and sim (MuJoCo). |
| `camera_calibration` package | An offline OpenCV calibration script in Python. It only runs during setup. |

## Threads and data flow

```mermaid
flowchart LR
    subgraph proc[One Rust process: xlerobot_runtime]
        subgraph io[Robot backend: real or sim]
            BL[Left bus thread<br/>arm 1-6 + head 7-8]
            BR[Right bus thread<br/>arm 1-6, wheels held]
            CAMS[Camera threads<br/>head + 2 wrist, timestamped]
        end
        CACHE[(Last-value caches<br/>joints with history,<br/>frames, temperatures)]
        PERC[Perception<br/>blade ball per arm,<br/>3D ball, ballistic filter]
        COORD[Coordinator<br/>ball owner, mode per arm,<br/>head aim]
        POL[Policies, ONNX<br/>balance, catch, juggle,<br/>hit, receive]
        SAFE[Safety layer<br/>limits, temperature, reach]
        LOG[MCAP log + live viewer]
    end
    BL --> CACHE
    BR --> CACHE
    CAMS --> CACHE
    CACHE --> PERC --> COORD --> POL --> SAFE
    SAFE --> BL
    SAFE --> BR
    COORD -- head goal --> SAFE
    CACHE --> LOG
    PERC --> LOG
    POL --> LOG
```

The control loop never waits on a bus or a camera: it reads the newest values from the caches. Joint history is kept for a
short window, so perception can use the head angles from the moment each frame was taken.

## Crates

| Crate | Job |
|---|---|
| `xlerobot_robot` | The `Robot` trait: observation in (radians, loads, temperatures, timestamp), goals out, release. Both backends implement it. |
| `xlerobot_bus` | rustypot on both ports, one thread each. Calibration mapping from the LeRobot JSON. Safety layer: joint limits, max step, temperature (65 C stop), reach check, torque off on fault. Wheels held stopped. |
| `xlerobot_camera` | V4L2 capture with timestamps, MJPG pass-through, buffer 2, one thread per camera (wrists 640x480, head 640x360: three 640x480 streams exceed USB 2.0). |
| `ball_perception` | Port of the Python detector (HSV threshold, ROI, connected components) and estimator (ONNX), plus the head-camera 3D position. Must match the Python output on recorded frames. |
| `ballistic_tracker` | Kalman filter with gravity and optional drag; predicts where and when the object crosses each plane. |
| `xlerobot_kinematics` | URDF forward kinematics, camera poses, IK for the catcher. |
| `policy_runner` | ONNX Runtime (`ort`) plus a contract file per policy: inputs, scaling, action history, rate, trained delay range. Refuses a model whose contract does not match. |
| `sim_gate` | A gate file run against MCAP logs from sim and robot; the sim-vs-real report. |
| `coordinator` | State machine per arm, ball ownership, policy choice, head aim. |
| `sim_backend` | The `Robot` trait for sim. MuJoCo runs in a Python process (xlerobot_rl) and serves joint states, rendered frames and the sim clock over a Unix socket; the runtime is unchanged. |
| `xlerobot_bench` | Bus rate, loop jitter, CPU and memory on the Jetson. |
| `xlerobot_ipc` | The control socket's protocol: JSON-RPC 2.0 over a Unix socket, a binary frame stream per camera, the Rust client every tool uses. |
| `xlerobot_runtime` | Wires it together: config, both bus owners, cameras, the control socket, MCAP logging, live viewer. |

Python stays for: training (xlerobot_rl), camera calibration, system identification and offline analysis of MCAP logs.

## Decisions and checks

- **Port the run loop, not just the bus.** The Python `run_real.py` also holds the start condition (ball resting near the
  centre), sag compensation, the gripper squeeze by load, the home check and the hold-and-rearm logic. All of it moves here
  with the same defaults.
- **Prove the port on the current task first.** The runtime runs the existing balancer and estimator (as ONNX) and must
  match the Python runtime's result (both arms, 4 minutes) before anything new is added. Stage 1.
- **The XLeRobot host/bridge holds the serial ports.** The runtime replaces it while it runs. The two never run together.
- **Not verified yet:** rustypot's loop rate on our buses from Rust with both ports plus the head (Stage 0, `xlerobot_bench`),
  which ONNX Runtime version the Jetson gets, and Rust V4L2 capture of three cameras at 30 fps.

## Prior art

- [microduck](https://github.com/pollen-robotics/microduck): the runtime pattern. Different robot and servos; the code is not ported.
- [rustypot](https://github.com/pollen-robotics/rustypot): the bus layer, used directly.
- [xlerobot-gravity-compensation](https://github.com/PrinceP/xlerobot-gravity-compensation): rustypot on these exact arms at
  250 Hz, the URDF joint mapping, and the measured 1.16 ms per 6-motor sync read.
