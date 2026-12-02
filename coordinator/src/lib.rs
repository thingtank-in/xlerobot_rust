//! The coordinator: what replaces ROS 2 lifecycle nodes.
//!
//! One state machine per arm (idle, armed, control, hold), which arm owns the ball, which policy
//! each arm runs right now (balance, catch, juggle, hit, receive) and where the head should look.
//! It reads the tracker and writes policy choices; it never touches the bus.
//!
//! Status: Stage 3 crate. The arm modes exist because the bus layer's hold-and-rearm logic
//! (Stage 1) needs them; task logic comes later.

/// What an arm is doing. Transitions are the only way to change it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmMode {
    /// Torque may be off. Nothing commanded.
    Idle,
    /// At home, waiting for the start condition (for balance: a ball resting near the centre).
    Armed,
    /// A policy is driving the arm.
    Control,
    /// Something tripped: the arm holds its last safe goal until re-armed.
    Hold,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    Arm,
    Start,
    Fault,
    Rearm,
    Disarm,
}

impl ArmMode {
    pub fn next(self, event: Event) -> ArmMode {
        use ArmMode::*;
        use Event::*;
        match (self, event) {
            (Idle, Arm) => Armed,
            (Armed, Start) => Control,
            (Armed | Control, Fault) => Hold,
            (Hold, Rearm) => Armed,
            (_, Disarm) => Idle,
            (m, _) => m,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fault_holds_and_rearm_returns_to_armed() {
        let m = ArmMode::Idle.next(Event::Arm).next(Event::Start);
        assert_eq!(m, ArmMode::Control);
        let m = m.next(Event::Fault);
        assert_eq!(m, ArmMode::Hold);
        assert_eq!(m.next(Event::Start), ArmMode::Hold, "cannot start from hold");
        assert_eq!(m.next(Event::Rearm), ArmMode::Armed);
        assert_eq!(m.next(Event::Disarm), ArmMode::Idle);
    }
}
