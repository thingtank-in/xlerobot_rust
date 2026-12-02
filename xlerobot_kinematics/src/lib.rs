//! Kinematics for the runtime, in place of TF2 and `robot_state_publisher`.
//!
//! Loads the XLeRobot URDF (both arms, both paddles, the head camera on its pan/tilt) and gives
//! forward kinematics with the [`k`](https://docs.rs/k) crate: the head-camera pose in each arm's
//! frame, computed from the head joint angles cached at the camera frame's timestamp, and the
//! paddle plane for the tracker. IK for the catcher (move the paddle under a predicted landing
//! point) comes with Stage 3.
//!
//! The URDF itself is `xlerobot_description` (Stage 2). The gravity model in
//! `PrinceP/xlerobot-gravity-compensation` already walks the MakerMods URDF in Rust and matched
//! Pinocchio to 2e-15 N m; its joint mapping (`q_urdf = sign * q_lerobot + offset`) is the one to
//! reuse here.
//!
//! Status: Stage 2 crate, types only.

/// LeRobot calibrated angle to URDF joint angle, per joint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointMap {
    pub sign: f64,
    pub offset_rad: f64,
}

impl JointMap {
    pub fn to_urdf(&self, q_lerobot_rad: f64) -> f64 {
        self.sign * q_lerobot_rad + self.offset_rad
    }

    pub fn to_lerobot(&self, q_urdf_rad: f64) -> f64 {
        (q_urdf_rad - self.offset_rad) / self.sign
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn joint_map_round_trips() {
        let m = JointMap {
            sign: -1.0,
            offset_rad: 0.5,
        };
        let q = 0.3;
        assert!((m.to_lerobot(m.to_urdf(q)) - q).abs() < 1e-12);
    }
}
