//! The bus layer of the XLeRobot runtime.
//!
//! XLeRobot has 17 STS3215 servos on two serial ports. The left port carries arm IDs 1-6 and the
//! head motors 7-8; the right port carries arm IDs 1-6 and the base wheels 7-9. One thread owns
//! each port, so the head is driven by whoever owns the left bus and the wheels are held stopped
//! by whoever owns the right one (docs/robot/xlerobot.md).
//!
//! Three things live here:
//! - [`servo`]: the STS3215 register map and one sync read / sync write per tick, on top of
//!   [rustypot](https://github.com/pollen-robotics/rustypot) (the same crate LeRobot 0.7 uses, so
//!   the register map and EEPROM-lock handling match it).
//! - [`calib`]: the LeRobot calibration JSON (`homing_offset`, `range_min`, `range_max`) and the
//!   raw-step to degrees/radians mapping, so poses and home files from the Python stack keep
//!   working.
//! - [`safety`]: the limits every policy goes through: joint range, maximum deviation from home,
//!   temperature stop, "cannot reach home" check, torque off on fault. Configuration only for
//!   now; the loop that applies it is Stage 1.
//!
//! Status: Stage 0 scaffold. The transport and the pure conversions are ported from
//! `PrinceP/xlerobot-gravity-compensation` (Apache-2.0). The `Robot` implementation is not written yet.

pub mod base;
pub mod calib;
pub mod owner;
pub mod safety;
pub mod servo;

pub use calib::{Calib, MotorCalib, load_lerobot_calibration};
pub use owner::{BusOwner, BusSnapshot, JointSample, Mode, Motor, MotorKind};
pub use safety::Safety;
pub use servo::{Bus, RawState, RegisterSnapshot};
