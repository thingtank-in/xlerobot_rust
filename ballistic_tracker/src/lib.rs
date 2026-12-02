//! A tracker for objects in free flight.
//!
//! Inputs: detections from any camera (pixel position plus a known object size, or a depth
//! value) and the camera pose at each detection's timestamp. Output: the object's 3D state with
//! uncertainty, and the predicted crossing of any plane: where, when, and how sure.
//!
//! The filter is a constant-acceleration Kalman filter with gravity and optional drag. There is
//! nothing sport-specific here on purpose: the words are "object", "plane" and "crossing", so the
//! crate serves catching, throwing and juggling projects alike. Python bindings (PyO3) are planned
//! so LeRobot users can use it without Rust (docs/design/release-plan.md).
//!
//! Status: Stage 2 crate. Today it has the types and the closed-form fall-time helper the filter
//! will use for its prediction step.

/// Standard gravity, m/s^2, positive down.
pub const G: f64 = 9.80665;

/// Position and velocity in a right-handed world frame with +z up, metres and metres per second.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct State {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
}

/// A horizontal plane at height `z_m`. General planes come with the filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HorizontalPlane {
    pub z_m: f64,
}

/// A predicted crossing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Crossing {
    /// Seconds from the state's time.
    pub dt_s: f64,
    pub pos: [f64; 3],
    pub vel: [f64; 3],
}

impl State {
    /// When and where the object, moving ballistically with no drag, next crosses the plane
    /// going down. `None` if it never reaches it.
    pub fn crossing_down(&self, plane: HorizontalPlane) -> Option<Crossing> {
        // z(t) = z0 + vz t - g t^2 / 2 = plane.z  ->  (g/2) t^2 - vz t + (plane.z - z0) = 0
        let a = G / 2.0;
        let b = -self.vel[2];
        let c = plane.z_m - self.pos[2];
        let disc = b * b - 4.0 * a * c;
        if disc < 0.0 {
            return None;
        }
        let t = (-b + disc.sqrt()) / (2.0 * a); // the later root: going down
        if t < 0.0 {
            return None;
        }
        let pos = [
            self.pos[0] + self.vel[0] * t,
            self.pos[1] + self.vel[1] * t,
            plane.z_m,
        ];
        let vel = [self.vel[0], self.vel[1], self.vel[2] - G * t];
        Some(Crossing { dt_s: t, pos, vel })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drop_from_30_cm_takes_about_a_quarter_second() {
        let s = State {
            pos: [0.0, 0.0, 0.3],
            vel: [0.0, 0.0, 0.0],
        };
        let c = s.crossing_down(HorizontalPlane { z_m: 0.0 }).unwrap();
        assert!((c.dt_s - (2.0 * 0.3 / G).sqrt()).abs() < 1e-12);
        assert!(c.vel[2] < 0.0);
    }

    #[test]
    fn toss_lands_where_it_should() {
        let s = State {
            pos: [0.0, 0.0, 0.0],
            vel: [1.0, 0.0, 2.0],
        };
        let c = s.crossing_down(HorizontalPlane { z_m: 0.0 }).unwrap();
        assert!((c.dt_s - 2.0 * 2.0 / G).abs() < 1e-12);
        assert!((c.pos[0] - c.dt_s).abs() < 1e-12);
        assert!(
            s.crossing_down(HorizontalPlane { z_m: 1.0 }).is_none(),
            "apex is 0.2 m"
        );
    }
}
