//! Server and client end to end on a temporary socket.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde_json::{Value, json};
use xlerobot_ipc::rpc::{METHOD_NOT_FOUND, Request, RpcError};
use xlerobot_ipc::{Client, ConnId, FrameHeader, Handler, Health, Reply, RobotState, Server};

struct Toy {
    calls: Mutex<Vec<String>>,
    disconnects: AtomicUsize,
}

impl Handler for Toy {
    fn call(&self, _conn: &ConnId, req: &Request) -> Result<Reply, RpcError> {
        self.calls.lock().unwrap().push(req.method.clone());
        match req.method.as_str() {
            "robot.health" => Ok(Reply::Value(
                serde_json::to_value(Health {
                    loop_hz: 30.0,
                    verdict: "healthy".into(),
                    ..Default::default()
                })
                .unwrap(),
            )),
            "robot.stop" => Ok(Reply::Value(json!({"ok": true}))),
            "robot.subscribe" => {
                let hz = req.params["hz"].as_f64().unwrap_or(0.0);
                assert_eq!(hz, 10.0);
                let (tx, rx) = mpsc::channel();
                std::thread::spawn(move || {
                    for seq in 1..=3u64 {
                        let st = RobotState {
                            seq,
                            mode: "idle".into(),
                            ..Default::default()
                        };
                        let n =
                            xlerobot_ipc::Notification::new("robot.state", serde_json::to_value(st).unwrap());
                        // Slow enough that the client's pending call sees at least one.
                        std::thread::sleep(Duration::from_millis(30));
                        if tx.send(n.to_line()).is_err() {
                            return;
                        }
                    }
                });
                Ok(Reply::Subscribe(rx))
            }
            "camera.subscribe" => {
                assert_eq!(req.params["id"], "left");
                let (tx, rx) = mpsc::channel();
                std::thread::spawn(move || {
                    for seq in 1..=2u64 {
                        let h = FrameHeader {
                            id: "left".into(),
                            seq,
                            t_ns: seq * 1000,
                            w: 640,
                            h: 480,
                        };
                        let jpeg = Arc::new(vec![seq as u8; 70_000]);
                        if tx.send((h, jpeg)).is_err() {
                            return;
                        }
                    }
                });
                Ok(Reply::Frames(rx))
            }
            m => Err(RpcError::method_not_found(m)),
        }
    }

    fn disconnected(&self, _conn: &ConnId) {
        self.disconnects.fetch_add(1, Ordering::SeqCst);
    }
}

fn start() -> (std::path::PathBuf, Arc<Toy>) {
    let dir = std::env::temp_dir().join(format!("xlerobot_ipc_test_{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let path = dir.join(format!("s{}.sock", rand_suffix()));
    let server = Server::bind(&path).unwrap();
    let toy = Arc::new(Toy {
        calls: Mutex::new(Vec::new()),
        disconnects: AtomicUsize::new(0),
    });
    let h: Arc<dyn Handler> = toy.clone();
    std::thread::spawn(move || server.serve(h));
    (path, toy)
}

fn rand_suffix() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos() as u64
}

#[test]
fn calls_errors_and_streams() {
    let (path, toy) = start();

    // Plain call and an error.
    let mut c = Client::connect(&path).unwrap();
    let h = c.health().unwrap();
    assert_eq!(h.verdict, "healthy");
    let err = c.call("robot.fly", json!({})).unwrap_err();
    assert!(err.to_string().contains(&METHOD_NOT_FOUND.to_string()), "{err}");

    // Subscribe, then make a call while notifications are flowing: they must be queued, not lost.
    let ok = c.subscribe(10.0).unwrap();
    assert_eq!(ok, Value::Bool(true));
    std::thread::sleep(Duration::from_millis(50));
    let stop = c.stop().unwrap();
    assert_eq!(stop, json!({"ok": true}));
    let mut seqs = Vec::new();
    while let Some(n) = c.next_notification(Duration::from_millis(500)).unwrap() {
        assert_eq!(n.method, "robot.state");
        let st: RobotState = serde_json::from_value(n.params).unwrap();
        seqs.push(st.seq);
        if seqs.len() == 3 {
            break;
        }
    }
    assert_eq!(seqs, vec![1, 2, 3]);
    assert!(
        c.next_notification(Duration::from_millis(100)).unwrap().is_none(),
        "timeout gives None"
    );
    drop(c);

    // Frames on a fresh connection.
    let c2 = Client::connect(&path).unwrap();
    let mut frames = c2.into_frame_stream("left", 30.0).unwrap();
    let (h1, j1) = frames.next_frame().unwrap();
    let (h2, j2) = frames.next_frame().unwrap();
    assert_eq!((h1.seq, h2.seq), (1, 2));
    assert_eq!(j1.len(), 70_000);
    assert_eq!(j2[0], 2);
    assert!(frames.next_frame().is_err(), "sender dropped, stream ends");

    std::thread::sleep(Duration::from_millis(100));
    assert_eq!(toy.disconnects.load(Ordering::SeqCst), 2);
    let calls = toy.calls.lock().unwrap().clone();
    assert_eq!(
        calls,
        [
            "robot.health",
            "robot.fly",
            "robot.subscribe",
            "robot.stop",
            "camera.subscribe"
        ]
    );
    let _ = std::fs::remove_dir_all(path.parent().unwrap());
}
