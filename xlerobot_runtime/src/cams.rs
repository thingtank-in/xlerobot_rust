//! Cameras behind the socket: one `xlerobot_camera::Camera` each, frames fanned out per subscriber.
//!
//! A camera that fails to open is logged and left out of `camera.list`; the robot still runs.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, sync_channel};
use std::time::Duration;

use xlerobot_camera::{Camera, CameraConfig};
use xlerobot_ipc::{CameraInfo, FrameHeader};

use crate::CameraEntry;

pub struct CameraHandle {
    id: String,
    cam: Arc<Camera>,
}

pub fn open_all(entries: &BTreeMap<String, CameraEntry>) -> BTreeMap<String, CameraHandle> {
    let mut out = BTreeMap::new();
    for (id, e) in entries {
        let config = CameraConfig {
            name: id.clone(),
            device: e.device.clone(),
            width: e.width,
            height: e.height,
            fps: e.fps,
            buffers: 2,
        };
        match Camera::open(config) {
            Ok(cam) => {
                println!(
                    "camera {id}: {} {}x{} @ {} fps",
                    e.device, e.width, e.height, e.fps
                );
                out.insert(
                    id.clone(),
                    CameraHandle {
                        id: id.clone(),
                        cam: Arc::new(cam),
                    },
                );
            }
            Err(err) => eprintln!("camera {id}: not available ({err:#})"),
        }
    }
    out
}

impl CameraHandle {
    pub fn info(&self) -> CameraInfo {
        let c = self.cam.config();
        CameraInfo {
            id: self.id.clone(),
            device: c.device.clone(),
            width: c.width,
            height: c.height,
            fps: c.fps,
        }
    }

    /// A stream of the newest frames at up to `fps`. A slow reader skips frames, never queues them.
    pub fn stream(&self, fps: f64) -> Receiver<(FrameHeader, Arc<Vec<u8>>)> {
        let (tx, rx) = sync_channel::<(FrameHeader, Arc<Vec<u8>>)>(1);
        let cam = self.cam.clone();
        let id = self.id.clone();
        let min_gap = Duration::from_secs_f64(1.0 / fps);
        std::thread::spawn(move || {
            let mut last_seq = 0;
            let mut last_sent: Option<std::time::Instant> = None;
            loop {
                let Some(f) = cam.wait_next(last_seq, Duration::from_secs(2)) else {
                    // No frame for 2 s (camera unplugged?). An empty frame tells the reader the
                    // stream is alive and lets this thread notice a reader that left.
                    let keepalive = FrameHeader {
                        id: id.clone(),
                        ..FrameHeader::default()
                    };
                    if tx.send((keepalive, Arc::new(Vec::new()))).is_err() {
                        break;
                    }
                    continue;
                };
                last_seq = f.seq;
                // Rate limit with slack: camera gaps jitter around 34 ms, so a strict 33.3 ms
                // minimum would skip every other frame at 30 fps.
                if let Some(t) = last_sent
                    && f.stamp.duration_since(t) < min_gap.mul_f64(0.85)
                {
                    continue;
                }
                let header = FrameHeader {
                    id: id.clone(),
                    seq: f.seq,
                    t_ns: f.t_ns,
                    w: f.width,
                    h: f.height,
                };
                // try_send: if the reader has not taken the previous frame, drop this one.
                match tx.try_send((header, f.jpeg.clone())) {
                    Ok(()) => last_sent = Some(f.stamp),
                    Err(std::sync::mpsc::TrySendError::Full(_)) => {}
                    Err(std::sync::mpsc::TrySendError::Disconnected(_)) => break,
                }
            }
        });
        rx
    }
}
