//! The three-wheel omni base: body velocity to wheel speeds, the same arithmetic as the XLeRobot
//! LeRobot plugin (`xlerobot.py`, `_body_to_wheel_raw`), so a base command means the same thing
//! here and in the Python stack.

use std::f64::consts::PI;

/// Wheel radius, m.
pub const WHEEL_RADIUS_M: f64 = 0.05;
/// Distance from the base centre to each wheel, m.
pub const BASE_RADIUS_M: f64 = 0.125;
/// Mounting angle of each wheel (left, back, right) in degrees, before the 90 degree frame shift.
pub const WHEEL_ANGLES_DEG: [f64; 3] = [240.0, 0.0, 120.0];
/// Wheel speeds are scaled down together so none exceeds this many steps per second.
pub const MAX_RAW: i32 = 3000;
/// Wheel motor ids on the right bus, in `WHEEL_ANGLES_DEG` order: left, back, right.
pub const WHEEL_IDS: [u8; 3] = [7, 8, 9];

/// Body velocity (x forward m/s, y left m/s, yaw deg/s) to raw wheel speeds in steps per second,
/// in the order left, back, right.
pub fn body_to_wheel_raw(vx: f64, vy: f64, wz_degps: f64) -> [i32; 3] {
    let wz = wz_degps.to_radians();
    let mut raw = [0.0f64; 3];
    for (i, a_deg) in WHEEL_ANGLES_DEG.iter().enumerate() {
        let a = (a_deg - 90.0).to_radians();
        let linear = a.cos() * vx + a.sin() * vy + BASE_RADIUS_M * wz;
        let degps = linear / WHEEL_RADIUS_M * 180.0 / PI;
        raw[i] = degps * 4096.0 / 360.0;
    }
    let max = raw.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    if max > MAX_RAW as f64 {
        let s = MAX_RAW as f64 / max;
        for v in &mut raw {
            *v *= s;
        }
    }
    [
        raw[0].round() as i32,
        raw[1].round() as i32,
        raw[2].round() as i32,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stopped_base_is_zero() {
        assert_eq!(body_to_wheel_raw(0.0, 0.0, 0.0), [0, 0, 0]);
    }

    #[test]
    fn forward_drives_left_and_right_opposite_and_back_little() {
        let [l, b, r] = body_to_wheel_raw(0.2, 0.0, 0.0);
        assert!(l.signum() == -r.signum() && l != 0, "{l} {b} {r}");
        assert!(b.abs() < 20, "back wheel nearly idle going straight: {b}");
    }

    #[test]
    fn rotation_turns_all_wheels_the_same_way() {
        let w = body_to_wheel_raw(0.0, 0.0, 60.0);
        assert!(w.iter().all(|v| v.signum() == w[0].signum() && *v != 0), "{w:?}");
    }

    #[test]
    fn scales_down_to_max_raw() {
        let w = body_to_wheel_raw(5.0, 0.0, 0.0);
        assert_eq!(w.iter().map(|v| v.abs()).max().unwrap(), MAX_RAW);
    }
}
