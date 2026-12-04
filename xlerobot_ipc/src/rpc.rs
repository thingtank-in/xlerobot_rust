//! JSON-RPC 2.0 lines: requests, responses, notifications, and the error codes the runtime uses.

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use serde_json::Value;

pub const METHOD_NOT_FOUND: i64 = -32601;
pub const INVALID_PARAMS: i64 = -32602;
pub const INTERNAL: i64 = -32603;
/// Another connection owns control.
pub const NOT_OWNER: i64 = -32001;
/// The robot is in fault mode; only `robot.release`, `robot.stop` and reads are accepted.
pub const FAULT: i64 = -32002;
/// The runtime cannot take this now (for example a second camera subscription on one connection).
pub const BUSY: i64 = -32003;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RpcError {
    pub code: i64,
    pub message: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub data: Option<Value>,
}

impl RpcError {
    pub fn new(code: i64, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            data: None,
        }
    }

    pub fn method_not_found(method: &str) -> Self {
        Self::new(METHOD_NOT_FOUND, format!("unknown method {method}"))
    }

    pub fn invalid_params(msg: impl Into<String>) -> Self {
        Self::new(INVALID_PARAMS, msg)
    }

    pub fn internal(msg: impl Into<String>) -> Self {
        Self::new(INTERNAL, msg)
    }
}

impl std::fmt::Display for RpcError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "rpc error {}: {}", self.code, self.message)
    }
}

impl std::error::Error for RpcError {}

/// A call. `id` is `None` for a notification sent by a client (rare; the runtime answers nothing).
#[derive(Debug, Clone, PartialEq)]
pub struct Request {
    pub id: Option<u64>,
    pub method: String,
    pub params: Value,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Response {
    pub id: u64,
    pub result: Result<Value, RpcError>,
}

/// A server-to-client message with no id: `robot.state` and friends.
#[derive(Debug, Clone, PartialEq)]
pub struct Notification {
    pub method: String,
    pub params: Value,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Incoming {
    Request(Request),
    Response(Response),
    Notification(Notification),
}

#[derive(Serialize, Deserialize)]
struct Wire {
    #[serde(default)]
    jsonrpc: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    id: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    method: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    params: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    result: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    error: Option<RpcError>,
}

/// Parse one line. Garbage, missing fields and a wrong `jsonrpc` version are errors.
pub fn parse_line(line: &str) -> Result<Incoming> {
    let w: Wire = serde_json::from_str(line.trim()).context("not a JSON-RPC object")?;
    if w.jsonrpc.as_deref() != Some("2.0") {
        bail!("jsonrpc must be \"2.0\"");
    }
    match (w.method, w.id, w.result, w.error) {
        (Some(method), id, None, None) => {
            let params = w.params.unwrap_or(Value::Null);
            Ok(match id {
                Some(_) => Incoming::Request(Request { id, method, params }),
                None => Incoming::Notification(Notification { method, params }),
            })
        }
        (None, Some(id), Some(result), None) => Ok(Incoming::Response(Response {
            id,
            result: Ok(result),
        })),
        (None, Some(id), None, Some(error)) => Ok(Incoming::Response(Response {
            id,
            result: Err(error),
        })),
        _ => bail!("line is neither a request, a response nor a notification"),
    }
}

impl Request {
    pub fn new(id: Option<u64>, method: impl Into<String>, params: Value) -> Self {
        Self {
            id,
            method: method.into(),
            params,
        }
    }

    /// Deserialize `params` into the type a method expects.
    pub fn params_as<T: serde::de::DeserializeOwned>(&self) -> std::result::Result<T, RpcError> {
        serde_json::from_value(self.params.clone()).map_err(|e| RpcError::invalid_params(e.to_string()))
    }

    pub fn to_line(&self) -> String {
        line(Wire {
            jsonrpc: Some("2.0".into()),
            id: self.id,
            method: Some(self.method.clone()),
            params: Some(self.params.clone()),
            result: None,
            error: None,
        })
    }
}

impl Response {
    pub fn to_line(&self) -> String {
        let (result, error) = match &self.result {
            Ok(v) => (Some(v.clone()), None),
            Err(e) => (None, Some(e.clone())),
        };
        line(Wire {
            jsonrpc: Some("2.0".into()),
            id: Some(self.id),
            method: None,
            params: None,
            result,
            error,
        })
    }
}

impl Notification {
    pub fn new(method: impl Into<String>, params: Value) -> Self {
        Self {
            method: method.into(),
            params,
        }
    }

    pub fn to_line(&self) -> String {
        line(Wire {
            jsonrpc: Some("2.0".into()),
            id: None,
            method: Some(self.method.clone()),
            params: Some(self.params.clone()),
            result: None,
            error: None,
        })
    }
}

fn line(w: Wire) -> String {
    let mut s = serde_json::to_string(&w).expect("wire types always serialise");
    s.push('\n');
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn three_shapes_round_trip() {
        let req = Request::new(Some(7), "robot.arm", json!({"arm": "left"}));
        assert_eq!(
            parse_line(&req.to_line()).unwrap(),
            Incoming::Request(req.clone())
        );
        let ok = Response {
            id: 7,
            result: Ok(json!({"ok": true})),
        };
        assert_eq!(parse_line(&ok.to_line()).unwrap(), Incoming::Response(ok));
        let err = Response {
            id: 8,
            result: Err(RpcError::method_not_found("robot.fly")),
        };
        assert_eq!(parse_line(&err.to_line()).unwrap(), Incoming::Response(err));
        let n = Notification::new("robot.state", json!({"seq": 1}));
        assert_eq!(parse_line(&n.to_line()).unwrap(), Incoming::Notification(n));
    }

    #[test]
    fn garbage_and_wrong_version_are_errors() {
        assert!(parse_line("not json").is_err());
        assert!(parse_line("{}").is_err());
        assert!(parse_line(r#"{"jsonrpc":"1.0","id":1,"method":"x"}"#).is_err());
        assert!(
            parse_line(r#"{"jsonrpc":"2.0","id":1}"#).is_err(),
            "neither result nor error"
        );
        assert!(
            parse_line(r#"{"jsonrpc":"2.0","id":1,"result":1,"error":{"code":1,"message":"x"}}"#).is_err()
        );
    }

    #[test]
    fn params_default_to_null_and_typed_params_report_invalid() {
        let r = match parse_line(r#"{"jsonrpc":"2.0","id":1,"method":"robot.stop"}"#).unwrap() {
            Incoming::Request(r) => r,
            _ => panic!(),
        };
        assert_eq!(r.params, Value::Null);
        let e = r.params_as::<crate::types::BaseIntent>().unwrap_err();
        assert_eq!(e.code, INVALID_PARAMS);
    }
}
