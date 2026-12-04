//! The listening side, for the runtime: one thread per connection, a [`Handler`] decides.
//!
//! A connection starts in line mode. A reply of [`Reply::Subscribe`] keeps it in line mode and
//! pushes every string from the receiver; incoming requests are still read and answered, so
//! `robot.stop` works on a subscribed connection. A reply of [`Reply::Frames`] switches the
//! connection to binary frames; nothing is read from it after that.

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex};

use anyhow::{Context, Result};
use serde_json::Value;

use crate::frame::write_frame;
use crate::rpc::{Incoming, Request, Response, RpcError, parse_line};
use crate::types::FrameHeader;

/// Identifies one connection for the lifetime of the server.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ConnId(pub u64);

pub enum Reply {
    Value(Value),
    /// Lines (each already ending in `\n`) to push on this connection until the sender drops.
    Subscribe(Receiver<String>),
    /// Switch to binary frames from this receiver until the sender drops.
    Frames(Receiver<(FrameHeader, Arc<Vec<u8>>)>),
}

pub trait Handler: Send + Sync {
    fn call(&self, conn: &ConnId, req: &Request) -> Result<Reply, RpcError>;
    fn disconnected(&self, conn: &ConnId);
}

pub struct Server {
    listener: UnixListener,
    path: PathBuf,
}

impl Server {
    /// Remove a stale socket file, then bind. The file is removed again on drop.
    pub fn bind(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref().to_path_buf();
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).with_context(|| format!("create {}", dir.display()))?;
        }
        if path.exists() {
            std::fs::remove_file(&path).with_context(|| format!("remove stale {}", path.display()))?;
        }
        let listener = UnixListener::bind(&path).with_context(|| format!("bind {}", path.display()))?;
        Ok(Self { listener, path })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Accept forever, one thread per connection. Returns only if `accept` fails.
    pub fn serve(self, handler: Arc<dyn Handler>) -> Result<()> {
        let next = AtomicU64::new(1);
        loop {
            let (stream, _) = self.listener.accept().context("accept")?;
            let id = ConnId(next.fetch_add(1, Ordering::Relaxed));
            let handler = handler.clone();
            std::thread::Builder::new()
                .name(format!("ipc-conn-{}", id.0))
                .spawn(move || {
                    let _ = serve_connection(stream, id, handler.as_ref());
                    handler.disconnected(&id);
                })
                .context("spawn connection thread")?;
        }
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

fn write_line(writer: &Mutex<UnixStream>, line: &str) -> Result<()> {
    let mut w = writer.lock().map_err(|_| anyhow::anyhow!("writer poisoned"))?;
    w.write_all(line.as_bytes())?;
    w.flush()?;
    Ok(())
}

fn serve_connection(stream: UnixStream, id: ConnId, handler: &dyn Handler) -> Result<()> {
    let writer = Arc::new(Mutex::new(stream.try_clone()?));
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    loop {
        line.clear();
        if reader.read_line(&mut line)? == 0 {
            return Ok(());
        }
        if line.trim().is_empty() {
            continue;
        }
        let req = match parse_line(&line) {
            Ok(Incoming::Request(r)) => r,
            Ok(Incoming::Notification(n)) => Request::new(None, n.method, n.params),
            Ok(Incoming::Response(_)) => continue,
            Err(e) => {
                let r = Response {
                    id: 0,
                    result: Err(RpcError::invalid_params(format!("bad line: {e}"))),
                };
                write_line(&writer, &r.to_line())?;
                continue;
            }
        };
        match handler.call(&id, &req) {
            Err(e) => reply(&writer, &req, Err(e))?,
            Ok(Reply::Value(v)) => reply(&writer, &req, Ok(v))?,
            Ok(Reply::Subscribe(rx)) => {
                reply(&writer, &req, Ok(Value::Bool(true)))?;
                // Push lines from here; keep reading requests on the stream in this thread.
                let w = writer.clone();
                let pusher = std::thread::spawn(move || -> Result<()> {
                    for l in rx {
                        write_line(&w, &l)?;
                    }
                    Ok(())
                });
                let result = read_loop(&mut reader, &writer, id, handler);
                drop(pusher);
                return result;
            }
            Ok(Reply::Frames(rx)) => {
                reply(&writer, &req, Ok(serde_json::json!({ "ok": true })))?;
                let mut w = writer.lock().map_err(|_| anyhow::anyhow!("writer poisoned"))?;
                for (header, jpeg) in rx {
                    write_frame(&mut *w, &header, &jpeg)?;
                }
                return Ok(());
            }
        }
    }
}

/// Requests on a subscribed connection: answered inline; a second stream reply is refused.
fn read_loop(
    reader: &mut BufReader<UnixStream>,
    writer: &Mutex<UnixStream>,
    id: ConnId,
    handler: &dyn Handler,
) -> Result<()> {
    let mut line = String::new();
    loop {
        line.clear();
        if reader.read_line(&mut line)? == 0 {
            return Ok(());
        }
        if line.trim().is_empty() {
            continue;
        }
        let req = match parse_line(&line) {
            Ok(Incoming::Request(r)) => r,
            Ok(Incoming::Notification(n)) => Request::new(None, n.method, n.params),
            _ => continue,
        };
        let result = match handler.call(&id, &req) {
            Ok(Reply::Value(v)) => Ok(v),
            Ok(_) => Err(RpcError::new(
                crate::rpc::BUSY,
                "this connection already carries a stream",
            )),
            Err(e) => Err(e),
        };
        reply(writer, &req, result)?;
    }
}

fn reply(writer: &Mutex<UnixStream>, req: &Request, result: Result<Value, RpcError>) -> Result<()> {
    let Some(id) = req.id else { return Ok(()) };
    write_line(writer, &Response { id, result }.to_line())
}
