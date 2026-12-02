//! Ball perception for the paddle tasks: a port of `perception/detector.py` and
//! `perception/estimator.py` from `PrinceP/xlerobot-pingpong-balance`.
//!
//! The wrist camera sees the paddle blade edge-on. The detector thresholds in HSV (orange ball,
//! or the white-ball mode with low saturation and high value), keeps only the strip right of the
//! blade line and above the handle, and takes the largest connected component. The estimator
//! (a small MLP, run through `policy_runner`) turns the blob's position and size into the ball's
//! position along the blade; a size correction (`r_corr`, 1.15 left / 1.2 right on XLeRobot)
//! calibrates it.
//!
//! Acceptance for Stage 1: on recorded frames the Rust detector must return the same blobs as the
//! Python one, frame by frame. The head-camera detector for 3D tracking (Stage 2) is added here
//! too, with the 40 mm ball size as the depth cue.

/// One detection in image coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detection {
    pub u_px: f64,
    pub v_px: f64,
    pub radius_px: f64,
    pub area_px: u32,
}

/// Which ball colour to threshold for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BallColour {
    Orange,
    White,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detection_is_plain_data() {
        let d = Detection {
            u_px: 1.0,
            v_px: 2.0,
            radius_px: 3.0,
            area_px: 28,
        };
        assert_eq!(d, d.clone());
    }
}
