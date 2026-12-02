//! The `Robot` trait: the one interface the control loop talks to.
//!
//! Two backends implement it: the real robot (`xlerobot_bus`: two serial buses and the cameras)
//! and the simulator (`sim_backend`: MuJoCo in a Python process behind a Unix socket). The
//! coordinator, the policies and the safety layer never know which one they are driving; that is
//! what lets every stage pass in sim first and then run unchanged on hardware
//! (docs/design/architecture.md, "Threads and data flow").
//!
//! Units at this boundary: radians and radians per second in the LeRobot calibrated frame,
//! load as a fraction of maximum output (-1..1), temperature in degrees Celsius, time as a
//! monotonic `Instant`. The bus layer owns the raw-step conversion.
//!
//! Filled in during Stage 1 (docs/design/architecture.md). Today it is the type definitions only.

use std::time::Instant;

use anyhow::Result;

/// One joint, as last read from the bus or the simulator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointState {
    pub position_rad: f64,
    pub velocity_radps: f64,
    /// Fraction of maximum output, signed. From Present_Load on the STS3215.
    pub load: f64,
    pub temperature_c: f64,
}

/// Everything the control loop reads in one tick: the newest cached values, never a blocking read.
#[derive(Debug, Clone)]
pub struct Observation {
    /// When the joint values were read on the bus.
    pub stamp: Instant,
    pub joints: Vec<JointState>,
}

/// Position goals for the joints the policy controls, in the same order as `Observation::joints`.
#[derive(Debug, Clone, PartialEq)]
pub struct Goals {
    pub position_rad: Vec<f64>,
}

/// A robot backend. Implementations keep their own threads; these calls return at once.
pub trait Robot {
    /// Human-readable joint names, in observation order.
    fn joint_names(&self) -> &[String];
    /// The newest observation. Never waits on a bus or a camera.
    fn observe(&mut self) -> Result<Observation>;
    /// Hand goals to the backend. On the real robot they pass through the safety layer first.
    fn command(&mut self, goals: &Goals) -> Result<()>;
    /// Torque off on every joint this backend owns. Must succeed even when the bus is unhealthy.
    fn release(&mut self) -> Result<()>;
}

/// A backend that returns what it was last commanded: for tests of the layers above.
#[derive(Debug, Default)]
pub struct EchoRobot {
    names: Vec<String>,
    last: Vec<f64>,
}

impl EchoRobot {
    pub fn new(names: &[&str]) -> Self {
        Self {
            names: names.iter().map(|s| s.to_string()).collect(),
            last: vec![0.0; names.len()],
        }
    }
}

impl Robot for EchoRobot {
    fn joint_names(&self) -> &[String] {
        &self.names
    }

    fn observe(&mut self) -> Result<Observation> {
        let joints = self
            .last
            .iter()
            .map(|&p| JointState {
                position_rad: p,
                velocity_radps: 0.0,
                load: 0.0,
                temperature_c: 25.0,
            })
            .collect();
        Ok(Observation {
            stamp: Instant::now(),
            joints,
        })
    }

    fn command(&mut self, goals: &Goals) -> Result<()> {
        anyhow::ensure!(goals.position_rad.len() == self.last.len(), "goal count mismatch");
        self.last.clone_from(&goals.position_rad);
        Ok(())
    }

    fn release(&mut self) -> Result<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn echo_robot_reports_last_goal() {
        let mut r = EchoRobot::new(&["shoulder_pan", "shoulder_lift"]);
        r.command(&Goals {
            position_rad: vec![0.1, -0.2],
        })
        .unwrap();
        let o = r.observe().unwrap();
        assert_eq!(o.joints[1].position_rad, -0.2);
        assert!(
            r.command(&Goals {
                position_rad: vec![0.0]
            })
            .is_err()
        );
    }
}
