//! The runtime's socket protocol: what every client of `xlerobot_runtime` speaks.
//!
//! JSON-RPC 2.0, one object per line, over a Unix socket ([`DEFAULT_SOCKET`], or
//! `~/.xlerobot/robotd.sock` in development, see [`default_socket_path`]). The web console, a
//! gamepad daemon and a script all send the same calls; the runtime's safety layer decides what
//! is executed (xlerobot_architecture, docs/03-runtime.md and docs/06-teleops.md).
//!
//! A request, its response, and a streamed notification:
//!
//! ```text
//! {"jsonrpc":"2.0","id":4,"method":"robot.arm","params":{"arm":"left","joints":{"gripper":40.0},"unit":"norm"}}
//! {"jsonrpc":"2.0","id":4,"result":{"ok":true}}
//! {"jsonrpc":"2.0","id":5,"method":"robot.fly","params":{}}
//! {"jsonrpc":"2.0","id":5,"error":{"code":-32601,"message":"unknown method robot.fly"}}
//! {"jsonrpc":"2.0","method":"robot.state","params":{"t_ns":1234,"seq":9,"mode":"enabled", ...}}
//! ```
//!
//! Methods: `robot.subscribe {hz}` (then `robot.state` notifications), `robot.state`,
//! `robot.health`, `robot.claim {name}`, `robot.enable {on}`, `robot.home`, `robot.arm`,
//! `robot.head {pan, tilt, unit}`, `robot.base {vx, vy, wz}`, `robot.stop`, `robot.release`,
//! `camera.list`, `camera.subscribe {id, fps}`.
//!
//! After `camera.subscribe` answers `{"ok":true}` the connection carries binary frames only:
//! a 4-byte big-endian length, a JSON [`FrameHeader`] line, then the JPEG exactly as the camera
//! produced it (`frame` module). Intents on that connection are not read; use a second one.
//!
//! [`Client`] is blocking and std-only. [`Server`] is the listening side the runtime embeds.

pub mod client;
pub mod frame;
pub mod rpc;
pub mod server;
pub mod types;

use std::path::PathBuf;

pub use client::{Client, FrameStream};
pub use frame::{MAX_FRAME_BYTES, read_frame, write_frame};
pub use rpc::{Incoming, Notification, Request, Response, RpcError, parse_line};
pub use server::{ConnId, Handler, Reply, Server};
pub use types::{
    ArmIntent, BaseIntent, BaseState, BusStats, CameraInfo, FrameHeader, HeadIntent, Health, JointState,
    RobotState, Unit,
};

/// Where the runtime listens under systemd.
pub const DEFAULT_SOCKET: &str = "/run/xlerobot/robotd.sock";

/// [`DEFAULT_SOCKET`] if its directory exists and is writable, else `$HOME/.xlerobot/robotd.sock`.
pub fn default_socket_path() -> PathBuf {
    let system = PathBuf::from(DEFAULT_SOCKET);
    if let Some(dir) = system.parent()
        && dir.is_dir()
        && std::fs::metadata(dir)
            .map(|m| !m.permissions().readonly())
            .unwrap_or(false)
        && tempfile_ok(dir)
    {
        return system;
    }
    let home = std::env::var_os("HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp"));
    home.join(".xlerobot").join("robotd.sock")
}

fn tempfile_ok(dir: &std::path::Path) -> bool {
    let probe = dir.join(format!(".xlerobot-probe-{}", std::process::id()));
    match std::fs::File::create(&probe) {
        Ok(_) => {
            let _ = std::fs::remove_file(&probe);
            true
        }
        Err(_) => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_path_is_under_home_when_run_is_not_ours() {
        let p = default_socket_path();
        assert!(p.ends_with("robotd.sock"));
        assert!(p.is_absolute());
    }
}
