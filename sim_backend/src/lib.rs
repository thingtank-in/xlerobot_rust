//! The simulated robot.
//!
//! MuJoCo runs in a Python process (`xlerobot_rl`), which serves joint states, rendered camera
//! frames and the sim clock over a Unix socket. This crate implements `xlerobot_robot::Robot`
//! over that socket, so the whole runtime, from perception to the safety layer, runs against the
//! simulator without a line changed. Direct MuJoCo bindings from Rust are an option to check later.
//!
//! The sim clock is the point: the runtime's "now" comes from the backend, so a slow renderer
//! does not look like latency, and a trained delay can be injected exactly.
//!
//! Status: Stage 1 crate. Today it has the wire message types only.

/// One message from the simulator, per tick.
#[derive(Debug, Clone, PartialEq)]
pub struct SimState {
    pub sim_time_s: f64,
    pub joint_pos_rad: Vec<f64>,
    pub joint_vel_radps: Vec<f64>,
}

/// One message to the simulator.
#[derive(Debug, Clone, PartialEq)]
pub struct SimCommand {
    pub goal_pos_rad: Vec<f64>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_are_plain_data() {
        let s = SimState {
            sim_time_s: 0.0,
            joint_pos_rad: vec![0.0],
            joint_vel_radps: vec![0.0],
        };
        assert_eq!(s, s.clone());
    }
}
