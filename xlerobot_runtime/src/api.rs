//! The socket handler: JSON-RPC methods onto `Robot`.

use std::collections::BTreeMap;
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde_json::{Value, json};
use xlerobot_ipc::rpc::{NOT_OWNER, RpcError};
use xlerobot_ipc::server::{ConnId, Handler, Reply};
use xlerobot_ipc::{ArmIntent, BaseIntent, HeadIntent, Notification};

use crate::robot::Robot;

pub struct Api {
    pub robot: Arc<Robot>,
    pub cameras: Mutex<BTreeMap<String, crate::cams::CameraHandle>>,
}

impl Api {
    fn require_owner(&self, conn: &ConnId) -> Result<(), RpcError> {
        let o = self.robot.owner_conn.lock().unwrap();
        match &*o {
            Some((id, _)) if *id == conn.0 => Ok(()),
            Some((_, name)) => Err(RpcError::new(
                NOT_OWNER,
                format!("{name} holds control; send robot.claim first"),
            )),
            None => Err(RpcError::new(NOT_OWNER, "no owner; send robot.claim first")),
        }
    }
}

impl Handler for Api {
    fn call(&self, conn: &ConnId, req: &xlerobot_ipc::Request) -> Result<Reply, RpcError> {
        let r = &self.robot;
        let ok = Ok(Reply::Value(json!({"ok": true})));
        match req.method.as_str() {
            "robot.state" => Ok(Reply::Value(
                serde_json::to_value(r.state()).map_err(|e| RpcError::internal(e.to_string()))?,
            )),
            "robot.health" => Ok(Reply::Value(
                serde_json::to_value(r.health()).map_err(|e| RpcError::internal(e.to_string()))?,
            )),
            "robot.claim" => {
                #[derive(serde::Deserialize)]
                struct P {
                    name: String,
                }
                let p: P = req.params_as()?;
                let mut o = r.owner_conn.lock().unwrap();
                match &*o {
                    Some((id, name)) if *id != conn.0 => {
                        Ok(Reply::Value(json!({"ok": false, "owner": name})))
                    }
                    _ => {
                        *o = Some((conn.0, p.name));
                        ok
                    }
                }
            }
            "robot.subscribe" => {
                #[derive(serde::Deserialize)]
                struct P {
                    #[serde(default = "default_hz")]
                    hz: f64,
                }
                fn default_hz() -> f64 {
                    30.0
                }
                let p: P = req.params_as()?;
                let hz = p.hz.clamp(1.0, 200.0);
                let (tx, rx) = mpsc::channel::<String>();
                let robot = r.clone();
                std::thread::spawn(move || {
                    let period = Duration::from_secs_f64(1.0 / hz);
                    loop {
                        let line = Notification::new(
                            "robot.state",
                            serde_json::to_value(robot.state()).unwrap_or(Value::Null),
                        )
                        .to_line();
                        if tx.send(line).is_err() {
                            break;
                        }
                        std::thread::sleep(period);
                    }
                });
                Ok(Reply::Subscribe(rx))
            }
            "robot.stop" => {
                r.stop();
                ok
            }
            "robot.enable" => {
                self.require_owner(conn)?;
                #[derive(serde::Deserialize)]
                struct P {
                    on: bool,
                }
                let p: P = req.params_as()?;
                r.enable(p.on);
                ok
            }
            "robot.release" => {
                self.require_owner(conn)?;
                r.stop();
                r.enable(false);
                ok
            }
            "robot.home" => {
                self.require_owner(conn)?;
                r.home().map_err(|e| RpcError::internal(e.to_string()))?;
                ok
            }
            "robot.arm" => {
                self.require_owner(conn)?;
                let p: ArmIntent = req.params_as()?;
                let prefix = format!("{}_arm_", p.arm);
                for (j, v) in &p.joints {
                    r.set_joint(&prefix, j, *v, p.unit)
                        .map_err(|e| RpcError::invalid_params(e.to_string()))?;
                }
                ok
            }
            "robot.head" => {
                self.require_owner(conn)?;
                let p: HeadIntent = req.params_as()?;
                if let Some(v) = p.pan {
                    r.set_joint("head_", "motor_1", v, p.unit)
                        .map_err(|e| RpcError::invalid_params(e.to_string()))?;
                }
                if let Some(v) = p.tilt {
                    r.set_joint("head_", "motor_2", v, p.unit)
                        .map_err(|e| RpcError::invalid_params(e.to_string()))?;
                }
                ok
            }
            "robot.base" => {
                self.require_owner(conn)?;
                let p: BaseIntent = req.params_as()?;
                r.set_base(p.vx, p.vy, p.wz)
                    .map_err(|e| RpcError::invalid_params(e.to_string()))?;
                ok
            }
            "camera.list" => {
                let cams = self.cameras.lock().unwrap();
                let list: Vec<_> = cams.values().map(|c| c.info()).collect();
                Ok(Reply::Value(
                    serde_json::to_value(list).map_err(|e| RpcError::internal(e.to_string()))?,
                ))
            }
            "camera.subscribe" => {
                #[derive(serde::Deserialize)]
                struct P {
                    id: String,
                    #[serde(default = "default_fps")]
                    fps: f64,
                }
                fn default_fps() -> f64 {
                    30.0
                }
                let p: P = req.params_as()?;
                let cams = self.cameras.lock().unwrap();
                let cam = cams
                    .get(&p.id)
                    .ok_or_else(|| RpcError::invalid_params(format!("no camera {}", p.id)))?;
                Ok(Reply::Frames(cam.stream(p.fps.clamp(1.0, 30.0))))
            }
            _ => Err(RpcError::method_not_found(&req.method)),
        }
    }

    fn disconnected(&self, conn: &ConnId) {
        let mut o = self.robot.owner_conn.lock().unwrap();
        if matches!(&*o, Some((id, _)) if *id == conn.0) {
            *o = None;
            drop(o);
            // The owner is gone: stop moving. Torque stays as it was so the arm does not drop.
            self.robot.stop();
        }
    }
}
