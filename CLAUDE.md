# Working in this repository

`CONTRIBUTING.md` is the reference: building, testing, layout, conventions. This page is the short list of things that are
easy to get backwards.

## Two buses, mixed devices

The left port carries arm ids 1-6 **and** the head motors 7-8. The right port carries arm ids 1-6 **and** the wheels 7-9.
Ids repeat across ports. A third process cannot open a port that is in use, so head control lives in whatever owns the left
bus, and the right bus owner must leave the wheels stopped. `config/xlerobot.toml` names a `bus_marker_id` per arm to catch
swapped `ttyACM` numbers. `docs/robot/xlerobot.md` owns these facts.

## The XLeRobot host/bridge holds the ports

The runtime and the XLeRobot host software never run at the same time. "Cannot open /dev/ttyACM0" almost always means the
bridge is still running, or the user is not in `dialout`.

## The safety layer is not optional

A policy produces goals; `xlerobot_bus::Safety` decides what reaches the motors. 65 C stops a run because a shoulder reached
71 C and tripped its cut-out just holding a pose. Do not add a code path that writes goals around it, not even for a test.

## Calibration is LeRobot's

Motors apply `homing_offset` themselves. Degrees are `(raw - mid) * 360 / 4095` with `mid` from `range_min`/`range_max`, the
same formula LeRobot uses, so home files and poses from the Python stack stay valid. Do not invent a second convention.

## Contracts are shared

`policy_runner::PolicyContract` is written by `xlerobot_rl.export.write_contract`. A field change here needs the same change
there, and the round-trip tests in both repos.

## Stage gates

A stage is done when the same test passes in sim and on the robot (`docs/design/release-plan.md`). "Works in the viewer" is
not done.
