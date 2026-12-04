//! A blocking client: one connection, calls with ids, notifications queued on the side.

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::Path;
use std::time::Duration;

use anyhow::{Context, Result, bail};
use serde::Serialize;
use serde_json::{Value, json};

use crate::frame::read_frame;
use crate::rpc::{Incoming, Notification, Request, parse_line};
use crate::types::{ArmIntent, BaseIntent, CameraInfo, FrameHeader, HeadIntent, Health, RobotState, Unit};

pub struct Client {
    reader: BufReader<UnixStream>,
    writer: UnixStream,
    next_id: u64,
    pending: VecDeque<Notification>,
}

impl Client {
    pub fn connect(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let stream = UnixStream::connect(path).with_context(|| format!("connect {}", path.display()))?;
        let writer = stream.try_clone()?;
        Ok(Self {
            reader: BufReader::new(stream),
            writer,
            next_id: 1,
            pending: VecDeque::new(),
        })
    }

    fn read_line(&mut self) -> Result<Option<String>> {
        let mut line = String::new();
        match self.reader.read_line(&mut line) {
            Ok(0) => bail!("connection closed by the runtime"),
            Ok(_) => Ok(Some(line)),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                Ok(None)
            }
            Err(e) => Err(e.into()),
        }
    }

    /// Send a request and wait for its response. Notifications that arrive meanwhile are queued
    /// for [`Client::next_notification`].
    pub fn call(&mut self, method: &str, params: impl Serialize) -> Result<Value> {
        let id = self.next_id;
        self.next_id += 1;
        let req = Request::new(Some(id), method, serde_json::to_value(params)?);
        self.reader.get_ref().set_read_timeout(None)?;
        self.writer.write_all(req.to_line().as_bytes())?;
        self.writer.flush()?;
        loop {
            let line = self
                .read_line()?
                .context("read timed out without a timeout set")?;
            match parse_line(&line).with_context(|| format!("bad line from the runtime: {}", line.trim()))? {
                Incoming::Response(r) if r.id == id => return r.result.map_err(|e| anyhow::anyhow!(e)),
                Incoming::Response(r) => bail!("response for unknown id {}", r.id),
                Incoming::Notification(n) => self.pending.push_back(n),
                Incoming::Request(_) => bail!("the runtime sent a request to a client"),
            }
        }
    }

    /// The next queued or arriving notification, or `None` when `timeout` passes first.
    pub fn next_notification(&mut self, timeout: Duration) -> Result<Option<Notification>> {
        if let Some(n) = self.pending.pop_front() {
            return Ok(Some(n));
        }
        self.reader.get_ref().set_read_timeout(Some(timeout))?;
        let line = self.read_line();
        self.reader.get_ref().set_read_timeout(None)?;
        match line? {
            None => Ok(None),
            Some(line) => match parse_line(&line)? {
                Incoming::Notification(n) => Ok(Some(n)),
                Incoming::Response(r) => bail!("unexpected response for id {} while idle", r.id),
                Incoming::Request(_) => bail!("the runtime sent a request to a client"),
            },
        }
    }

    pub fn state(&mut self) -> Result<RobotState> {
        Ok(serde_json::from_value(self.call("robot.state", json!({}))?)?)
    }

    pub fn health(&mut self) -> Result<Health> {
        Ok(serde_json::from_value(self.call("robot.health", json!({}))?)?)
    }

    /// Turn this connection into a `robot.state` stream at up to `hz`; read it with
    /// [`Client::next_notification`].
    pub fn subscribe(&mut self, hz: f64) -> Result<Value> {
        self.call("robot.subscribe", json!({ "hz": hz }))
    }

    pub fn arm(&mut self, intent: &ArmIntent) -> Result<Value> {
        self.call("robot.arm", intent)
    }

    pub fn head(&mut self, pan: Option<f64>, tilt: Option<f64>, unit: Unit) -> Result<Value> {
        self.call("robot.head", HeadIntent { pan, tilt, unit })
    }

    pub fn base(&mut self, vx: f64, vy: f64, wz: f64) -> Result<Value> {
        self.call("robot.base", BaseIntent { vx, vy, wz })
    }

    pub fn stop(&mut self) -> Result<Value> {
        self.call("robot.stop", json!({}))
    }

    pub fn enable(&mut self, on: bool) -> Result<Value> {
        self.call("robot.enable", json!({ "on": on }))
    }

    pub fn home(&mut self) -> Result<Value> {
        self.call("robot.home", json!({}))
    }

    pub fn release(&mut self) -> Result<Value> {
        self.call("robot.release", json!({}))
    }

    pub fn claim(&mut self, name: &str) -> Result<Value> {
        self.call("robot.claim", json!({ "name": name }))
    }

    pub fn camera_list(&mut self) -> Result<Vec<CameraInfo>> {
        Ok(serde_json::from_value(self.call("camera.list", json!({}))?)?)
    }

    /// Ask for frames of camera `id` at up to `fps`; the connection then carries binary frames only.
    pub fn into_frame_stream(mut self, id: &str, fps: f64) -> Result<FrameStream> {
        self.call("camera.subscribe", json!({ "id": id, "fps": fps }))?;
        Ok(FrameStream { reader: self.reader })
    }
}

/// A connection that now carries binary frames.
pub struct FrameStream {
    reader: BufReader<UnixStream>,
}

impl FrameStream {
    pub fn next_frame(&mut self) -> Result<(FrameHeader, Vec<u8>)> {
        read_frame(&mut self.reader)
    }

    pub fn set_timeout(&mut self, timeout: Option<Duration>) -> Result<()> {
        Ok(self.reader.get_ref().set_read_timeout(timeout)?)
    }
}
