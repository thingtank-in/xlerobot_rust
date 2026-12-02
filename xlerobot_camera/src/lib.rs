//! Camera capture for the runtime: the two wrist cameras and the head camera, each on its own
//! thread, each frame stamped when it arrives.
//!
//! What the Python runtime learned about these cameras (docs/robot/xlerobot.md):
//! - All three Innomaker U20CAM units report the same serial number, so a camera is selected by
//!   USB port through `/dev/v4l/by-path`, never by `/dev/videoN`.
//! - 640x480 MJPG. There is no 320x240 mode; OpenCV silently fell back to 640x360 (16:9), which
//!   distorts the 4:3 image the estimator was trained on.
//! - A buffer of 1 halves the frame rate on these cameras. Buffer 2 gives 29.6 fps on both
//!   wrist cameras at once. Auto exposure's dynamic frame rate is switched off.
//!
//! Stage 0 checks that all three cameras capture at 30 fps together on the Jetson from Rust.
//! Today this crate holds the types only.

use std::time::Instant;

/// How to open one camera.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CameraConfig {
    /// A `/dev/v4l/by-path/...` device, stable across boots.
    pub device: String,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    /// V4L2 buffer count. 2 on the Innomaker cameras.
    pub buffers: u32,
}

impl CameraConfig {
    /// The settings that worked for the Innomaker wrist cameras on XLeRobot.
    pub fn innomaker(device: &str) -> Self {
        Self {
            device: device.to_string(),
            width: 640,
            height: 480,
            fps: 30,
            buffers: 2,
        }
    }
}

/// One decoded frame.
#[derive(Debug, Clone)]
pub struct Frame {
    /// When the frame was received from the driver.
    pub stamp: Instant,
    pub width: u32,
    pub height: u32,
    /// Packed BGR, row-major.
    pub bgr: Vec<u8>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn innomaker_defaults_are_the_measured_ones() {
        let c = CameraConfig::innomaker("/dev/v4l/by-path/x");
        assert_eq!((c.width, c.height, c.fps, c.buffers), (640, 480, 30, 2));
    }
}
