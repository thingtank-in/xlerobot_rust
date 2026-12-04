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
//! Thread model: [`Camera::open`] configures the V4L2 device (MJPG, size, fps, buffer count,
//! `exposure_dynamic_framerate = 0` when the driver has it) and spawns one capture thread that
//! loops over a memory-mapped stream. Each frame is copied out of the driver buffer into a fresh
//! `Arc<Vec<u8>>` exactly as delivered (no decode, no re-encode), stamped, numbered, and stored in
//! a last-value slot. Readers take a clone of the `Arc` with [`Camera::latest`] or block for the
//! next one with [`Camera::wait_next`]; the capture thread never waits on a reader. Capture errors
//! are counted and retried after 100 ms; thirty in a row reopen the device. Dropping the `Camera`
//! stops and joins its thread.
//!
//! Measured on the Jetson Orin Nano, JetPack 7.2.2, 2026-12-04 with `examples/capture_bench.rs`,
//! all three cameras at once for 15 s, buffer 2, 0 errors each:
//!
//! | camera | size | frames | steady fps | gap mean | gap max |
//! |---|---|---|---|---|---|
//! | head `usb-0:2.1` | 640x360 | 429 | 29.5 | 33.9 ms | 36.8 ms |
//! | left `usb-0:2.3` | 640x480 | 422 | 29.5 | 33.9 ms | 36.2 ms |
//! | right `usb-0:1.1` | 640x480 | 415 | 29.5 | 33.9 ms | 36.3 ms |
//!
//! All three share one USB 2.0 bus and each 640x480 MJPG stream makes the driver reserve the
//! camera's largest isochronous packet (3072 bytes per microframe). Two such streams fill the bus;
//! the third fails to start with `ENOSPC` ("Not enough bandwidth for altsetting 5" in dmesg),
//! whichever camera is third. The cameras offer only 30 fps, so a lower rate is not available,
//! and the `uvcvideo` FIX_BANDWIDTH quirk only applies to uncompressed formats. What works: one
//! camera at 640x360 (the head), which the camera streams with a smaller packet. Use
//! [`CameraConfig::innomaker_head`] for it.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use v4l::buffer::Type;
use v4l::io::traits::CaptureStream;
use v4l::video::Capture;
use v4l::{Device, FourCC};

/// How to open one camera.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CameraConfig {
    /// Short name used in logs and streams: `head`, `left`, `right`.
    pub name: String,
    /// A `/dev/v4l/by-path/...` device, stable across boots.
    pub device: String,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    /// V4L2 buffer count. 2 on the Innomaker cameras.
    pub buffers: u32,
}

impl CameraConfig {
    /// The head camera: 640x360 so that three cameras fit the USB 2.0 bus (crate docs).
    pub fn innomaker_head(name: &str, device: &str) -> Self {
        Self {
            height: 360,
            ..Self::innomaker(name, device)
        }
    }

    /// The settings that worked for the Innomaker wrist cameras on XLeRobot.
    pub fn innomaker(name: &str, device: &str) -> Self {
        Self {
            name: name.to_string(),
            device: device.to_string(),
            width: 640,
            height: 480,
            fps: 30,
            buffers: 2,
        }
    }
}

/// One MJPG frame as the camera delivered it.
#[derive(Debug, Clone)]
pub struct Frame {
    /// Counts from 1 per camera; a gap means a frame was dropped by the driver.
    pub seq: u64,
    /// When the frame was received from the driver.
    pub stamp: Instant,
    /// `stamp` as nanoseconds since the process epoch ([`epoch`]), the clock the runtime logs in.
    pub t_ns: u64,
    pub width: u32,
    pub height: u32,
    /// JPEG bytes, trimmed to what the driver filled.
    pub jpeg: Arc<Vec<u8>>,
}

/// The process-wide monotonic epoch every `t_ns` is relative to.
pub fn epoch() -> Instant {
    static EPOCH: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    *EPOCH.get_or_init(Instant::now)
}

/// What the capture thread has done so far.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CameraStats {
    pub frames: u64,
    /// Frames over the last second.
    pub fps: f64,
    pub errors: u64,
    pub last_error: Option<String>,
}

#[derive(Default)]
struct Slot {
    frame: Option<Frame>,
    last_error: Option<String>,
    /// Arrival stamps of the last second, for the fps figure.
    recent: std::collections::VecDeque<Instant>,
}

struct Shared {
    slot: Mutex<Slot>,
    changed: Condvar,
    frames: AtomicU64,
    errors: AtomicU64,
    stop: AtomicBool,
}

/// One camera on its own capture thread.
pub struct Camera {
    config: CameraConfig,
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl Camera {
    /// Open the device, set MJPG at the configured size and rate, and start capturing.
    pub fn open(config: CameraConfig) -> Result<Self> {
        let dev = open_device(&config)?;
        let shared = Arc::new(Shared {
            slot: Mutex::new(Slot::default()),
            changed: Condvar::new(),
            frames: AtomicU64::new(0),
            errors: AtomicU64::new(0),
            stop: AtomicBool::new(false),
        });
        let thread = {
            let shared = shared.clone();
            let config = config.clone();
            std::thread::Builder::new()
                .name(format!("cam-{}", config.name))
                .spawn(move || capture_loop(dev, config, shared))
                .context("spawn capture thread")?
        };
        Ok(Self {
            config,
            shared,
            thread: Some(thread),
        })
    }

    pub fn name(&self) -> &str {
        &self.config.name
    }

    pub fn config(&self) -> &CameraConfig {
        &self.config
    }

    /// The newest frame, if any has arrived. Cheap: clones an `Arc`.
    pub fn latest(&self) -> Option<Frame> {
        self.shared.slot.lock().unwrap().frame.clone()
    }

    /// Block until a frame newer than `after_seq` arrives, or `timeout` passes.
    pub fn wait_next(&self, after_seq: u64, timeout: Duration) -> Option<Frame> {
        let deadline = Instant::now() + timeout;
        let mut slot = self.shared.slot.lock().unwrap();
        loop {
            if let Some(f) = &slot.frame
                && f.seq > after_seq
            {
                return Some(f.clone());
            }
            let now = Instant::now();
            if now >= deadline {
                return None;
            }
            let (guard, _) = self.shared.changed.wait_timeout(slot, deadline - now).unwrap();
            slot = guard;
        }
    }

    pub fn stats(&self) -> CameraStats {
        let slot = self.shared.slot.lock().unwrap();
        let cutoff = Instant::now() - Duration::from_secs(1);
        let fps = slot.recent.iter().filter(|t| **t >= cutoff).count() as f64;
        CameraStats {
            frames: self.shared.frames.load(Ordering::Relaxed),
            fps,
            errors: self.shared.errors.load(Ordering::Relaxed),
            last_error: slot.last_error.clone(),
        }
    }
}

impl Drop for Camera {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn open_device(config: &CameraConfig) -> Result<Device> {
    let dev = Device::with_path(&config.device).with_context(|| format!("open {}", config.device))?;
    let mut fmt = dev
        .format()
        .with_context(|| format!("{}: query format", config.device))?;
    fmt.width = config.width;
    fmt.height = config.height;
    fmt.fourcc = FourCC::new(b"MJPG");
    let got = dev
        .set_format(&fmt)
        .with_context(|| format!("{}: set format", config.device))?;
    if got.fourcc != FourCC::new(b"MJPG") || got.width != config.width || got.height != config.height {
        bail!(
            "{}: wanted {}x{} MJPG, driver gave {}x{} {}",
            config.device,
            config.width,
            config.height,
            got.width,
            got.height,
            got.fourcc
        );
    }
    let params = v4l::video::capture::Parameters::with_fps(config.fps);
    let got = dev
        .set_params(&params)
        .with_context(|| format!("{}: set fps", config.device))?;
    let fps = if got.interval.numerator == 0 {
        0.0
    } else {
        got.interval.denominator as f64 / got.interval.numerator as f64
    };
    if (fps - config.fps as f64).abs() > 0.5 {
        eprintln!(
            "{}: asked for {} fps, driver reports {:.1}",
            config.name, config.fps, fps
        );
    }
    // Auto exposure's dynamic frame rate halves the rate in low light; switch it off if the
    // driver exposes the control (uvcvideo calls it exposure_dynamic_framerate).
    if let Ok(controls) = dev.query_controls() {
        for c in controls {
            if c.name.to_lowercase().replace(' ', "_") == "exposure_dynamic_framerate" {
                let _ = dev.set_control(v4l::Control {
                    id: c.id,
                    value: v4l::control::Value::Boolean(false),
                });
                let _ = dev.set_control(v4l::Control {
                    id: c.id,
                    value: v4l::control::Value::Integer(0),
                });
            }
        }
    }
    Ok(dev)
}

fn capture_loop(mut dev: Device, config: CameraConfig, shared: Arc<Shared>) {
    let mut consecutive_errors = 0u32;
    'reopen: loop {
        let mut stream = match v4l::io::mmap::Stream::with_buffers(&dev, Type::VideoCapture, config.buffers) {
            Ok(s) => s,
            Err(e) => {
                record_error(&shared, &format!("stream: {e}"));
                std::thread::sleep(Duration::from_millis(500));
                if shared.stop.load(Ordering::SeqCst) {
                    return;
                }
                match open_device(&config) {
                    Ok(d) => dev = d,
                    Err(e) => record_error(&shared, &format!("reopen: {e}")),
                }
                continue 'reopen;
            }
        };
        while !shared.stop.load(Ordering::SeqCst) {
            match stream.next() {
                Ok((buf, meta)) => {
                    consecutive_errors = 0;
                    let used = (meta.bytesused as usize).min(buf.len());
                    if used < 4 || buf[0] != 0xFF || buf[1] != 0xD8 {
                        record_error(&shared, &format!("frame of {used} bytes is not a JPEG"));
                        continue;
                    }
                    let stamp = Instant::now();
                    let seq = shared.frames.fetch_add(1, Ordering::Relaxed) + 1;
                    let frame = Frame {
                        seq,
                        stamp,
                        t_ns: stamp.duration_since(epoch()).as_nanos() as u64,
                        width: config.width,
                        height: config.height,
                        jpeg: Arc::new(buf[..used].to_vec()),
                    };
                    let mut slot = shared.slot.lock().unwrap();
                    slot.frame = Some(frame);
                    slot.recent.push_back(stamp);
                    let cutoff = stamp - Duration::from_secs(2);
                    while slot.recent.front().is_some_and(|t| *t < cutoff) {
                        slot.recent.pop_front();
                    }
                    drop(slot);
                    shared.changed.notify_all();
                }
                Err(e) => {
                    consecutive_errors += 1;
                    record_error(&shared, &format!("capture: {e}"));
                    std::thread::sleep(Duration::from_millis(100));
                    if consecutive_errors >= 30 {
                        consecutive_errors = 0;
                        drop(stream);
                        match open_device(&config) {
                            Ok(d) => dev = d,
                            Err(e) => record_error(&shared, &format!("reopen: {e}")),
                        }
                        continue 'reopen;
                    }
                }
            }
        }
        return;
    }
}

fn record_error(shared: &Shared, msg: &str) {
    shared.errors.fetch_add(1, Ordering::Relaxed);
    let mut slot = shared.slot.lock().unwrap();
    if slot.last_error.as_deref() != Some(msg) {
        eprintln!("camera: {msg}");
    }
    slot.last_error = Some(msg.to_string());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn innomaker_defaults_are_the_measured_ones() {
        let c = CameraConfig::innomaker("left", "/dev/v4l/by-path/x");
        assert_eq!((c.width, c.height, c.fps, c.buffers), (640, 480, 30, 2));
        assert_eq!(c.name, "left");
        let h = CameraConfig::innomaker_head("head", "/dev/v4l/by-path/y");
        assert_eq!((h.width, h.height, h.fps), (640, 360, 30));
        let text = toml_like(&c);
        assert!(text.contains("by-path"));
    }

    fn toml_like(c: &CameraConfig) -> String {
        serde_json::to_string(c).unwrap()
    }

    #[test]
    fn frame_holds_the_bytes_untouched() {
        let jpeg = Arc::new(vec![0xFF, 0xD8, 1, 2, 0xFF, 0xD9]);
        let f = Frame {
            seq: 1,
            stamp: Instant::now(),
            t_ns: 5,
            width: 640,
            height: 480,
            jpeg: jpeg.clone(),
        };
        assert!(Arc::ptr_eq(&f.jpeg, &jpeg));
        assert_eq!(f.clone().jpeg.len(), 6);
    }

    #[test]
    fn missing_device_is_an_error() {
        let err = Camera::open(CameraConfig::innomaker("none", "/dev/v4l/by-path/does-not-exist")).err();
        assert!(err.is_some());
        assert!(format!("{:#}", err.unwrap()).contains("does-not-exist"));
    }
}
