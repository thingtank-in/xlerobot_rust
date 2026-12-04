# The robot: facts the runtime depends on

Measured on a MakerMods XLeRobot with a Jetson Orin Nano, 2026-11 on JetPack 6 and re-checked 2026-12-04 on JetPack 7.2.2.
Source: the Python balancer's notes (`PrinceP/xlerobot-pingpong-balance`, `docs/XLEROBOT.md`) and
`PrinceP/xlerobot-gravity-compensation`.

## Computer

Jetson Orin Nano dev kit, JetPack 7.2.2 (L4T R39.2.2, Ubuntu 24.04, kernel 6.8 tegra, Python 3.12), NVMe root,
`MAXN_SUPER` power mode. Only this repo lives on it (`~/thingtank-in/xlerobot_rust`, built with rustup stable); training
stays on the laptop. The user is in `dialout` for the serial ports. `xlerobot_bench` on JetPack 7.2.2 gives the same bus
numbers as JetPack 6: 200 sync reads of 6 motors in 0.23 s, 1.16 ms per read, about 860 Hz, 0 failures, on both buses.

## Buses and motors

| | Left | Right |
|---|---|---|
| Serial port | `/dev/ttyACM0` | `/dev/ttyACM1` |
| Arm motors | ids 1-6 (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper) | ids 1-6 |
| Also on the bus | head motors 7-8 | base wheels 7-9 |
| Calibration prefix | `left_arm_` | `right_arm_` |

- 1 Mbaud. A 6-motor sync read of position, speed and load takes 1.16 ms; a sync write needs no reply. 250 Hz is possible on
  one bus; the runtime loop is 30 Hz.
- Ids repeat across ports, so a swapped `ttyACM` number is caught by pinging a marker id that exists on one bus only.
- The XLeRobot host/bridge holds both ports while it runs. Stop it first.
- Firmware 3.10, 12.1 V supply. Torque on closes the EEPROM lock; the runtime never writes EEPROM.

## Calibration

One LeRobot JSON for the whole robot (`~/.cache/huggingface/lerobot/calibration/robots/xlerobot/xlerobot_3wheel.json`), one
entry per motor with `id`, `homing_offset`, `range_min`, `range_max`. The motor applies the homing offset. Degrees are
`(raw - mid) * 360 / 4095`. Calibrate with each arm in the middle pose (upper arm up, forearm forward, wrist straight): a
calibration done folded at rest gave `shoulder_lift` and `elbow_flex` the whole encoder circle, so the usable range ended at
the rest pose.

## Cameras (Innomaker U20CAM, three on one USB 2.0 hub)

- All three report the same serial number: select by USB port through `/dev/v4l/by-path`, never `/dev/videoN`.
- Port numbers depend on the kernel. On JetPack 7.2.2 (kernel 6.8): left wrist `2.3`
  (`/dev/v4l/by-path/platform-3610000.usb-usb-0:2.3:1.0-video-index0`), right wrist `1.1`, head `2.1`. On JetPack 6
  (kernel 5.15) the same cables were left `2.4`, right `2.2`, head `2.1`. Re-check after any OS or hub change by covering
  one lens and grabbing a frame from each camera (`v4l2-ctl --stream-to`); the dark frame names the covered one.
- 640x480 MJPG on the wrists. No 320x240 mode (OpenCV silently fell back to 640x360, 16:9, distorting the 4:3 image the estimator expects).
- The head runs at 640x360: three 640x480 MJPG streams do not fit the USB 2.0 bus (the third camera fails with ENOSPC, "Not
  enough bandwidth for altsetting 5", whichever camera and port). Measured 2026-12-04 on JetPack 7.2.2: all three at once then
  stream at 29.5 fps each (`xlerobot_camera/examples/capture_bench.rs`).
- Buffer size 1 halves the frame rate (15 fps). Buffer 2 gives 29.6 fps on both wrist cameras at once.
- Auto exposure's dynamic frame rate is switched off (`exposure_dynamic_framerate=0`).
- Head camera: model, depth and fps still to be checked (Stage 0).

## Servos

- P gain 64 for the paddle tasks. At 32, `shoulder_lift` moved only 15 % of a 3 deg step with the paddle; at 64 every joint
  tracks within 6 %.
- Heat: a home pose with the upper arm far forward took the left shoulder to 71 C and tripped its overheat cut-out (status
  flag 4). The runtime stops at 65 C, keeps the upper arm near upright at home, and releases torque between runs.
- Refuse to start if a joint cannot reach home within 5 deg: the arm is blocked or a motor has no torque.
- Gear backlash and step responses per joint are measured in Stage 0 and feed the actuator model in xlerobot_rl.
