use core::fmt;
use embedded_trig_fixed::Fixed;

use crate::rot2::Rot2;
use crate::util::{div, sinc_cosc, zero, LieError};
use crate::vec2::Vec2;

/// se(2) tangent vector: body-frame linear velocity `(vx, vy)` and angular velocity `w`.
#[derive(Clone, Copy)]
pub struct Twist2 {
    pub vx: Fixed,
    pub vy: Fixed,
    pub w: Fixed,
}

impl Twist2 {
    pub const fn new(vx: Fixed, vy: Fixed, w: Fixed) -> Self {
        Self { vx, vy, w }
    }
    /// Scales the twist, e.g. by a time step `dt`.
    pub fn scale(&self, k: Fixed) -> Twist2 {
        Twist2::new(self.vx * k, self.vy * k, self.w * k)
    }
}

impl fmt::Debug for Twist2 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Twist2(raw {}, {}, {})",
            self.vx.to_raw(),
            self.vy.to_raw(),
            self.w.to_raw()
        )
    }
}

/// SE(2) pose: rotation + translation, in Q16.16.
#[derive(Clone, Copy)]
pub struct Pose2 {
    pub rot: Rot2,
    pub t: Vec2,
}

impl Pose2 {
    pub fn identity() -> Self {
        Self {
            rot: Rot2::identity(),
            t: Vec2::zero(),
        }
    }

    pub fn new(x: Fixed, y: Fixed, theta: Fixed) -> Self {
        Self {
            rot: Rot2::from_angle(theta),
            t: Vec2::new(x, y),
        }
    }

    pub fn x(&self) -> Fixed {
        self.t.x
    }
    pub fn y(&self) -> Fixed {
        self.t.y
    }
    pub fn theta(&self) -> Fixed {
        self.rot.angle()
    }

    /// Group composition `self * other` (apply `other` first, then `self`).
    pub fn compose(&self, other: &Pose2) -> Pose2 {
        Pose2 {
            rot: self.rot.compose(&other.rot),
            t: self.t + self.rot.rotate(other.t),
        }
    }

    pub fn inverse(&self) -> Pose2 {
        let r = self.rot.inverse();
        Pose2 {
            rot: r,
            t: -r.rotate(self.t),
        }
    }

    /// Relative pose `self^-1 * other`.
    pub fn between(&self, other: &Pose2) -> Pose2 {
        self.inverse().compose(other)
    }

    /// Transforms a point from the local frame to the parent frame.
    pub fn transform_point(&self, p: Vec2) -> Vec2 {
        self.rot.rotate(p) + self.t
    }

    /// Transforms a point from the parent frame to the local frame.
    pub fn inverse_transform_point(&self, p: Vec2) -> Vec2 {
        self.rot.inverse().rotate(p - self.t)
    }

    /// Exponential map se(2) -> SE(2).
    pub fn exp(tw: &Twist2) -> Pose2 {
        // sinc_cosc never divides by zero for |w| >= threshold.
        let (a, b) = sinc_cosc(tw.w).unwrap_or((Fixed::ONE, zero()));
        Pose2 {
            rot: Rot2::from_angle(tw.w),
            t: Vec2::new(a * tw.vx - b * tw.vy, b * tw.vx + a * tw.vy),
        }
    }

    /// Logarithm map SE(2) -> se(2).
    pub fn log(&self) -> Result<Twist2, LieError> {
        let w = self.rot.angle();
        let (a, b) = sinc_cosc(w).ok_or(LieError::DivisionByZero)?;
        let den = a * a + b * b;
        let vx = div(a * self.t.x + b * self.t.y, den).ok_or(LieError::DivisionByZero)?;
        let vy = div(a * self.t.y - b * self.t.x, den).ok_or(LieError::DivisionByZero)?;
        Ok(Twist2::new(vx, vy, w))
    }

    /// Integrates a body-frame twist over `dt` seconds (dead reckoning / odometry).
    pub fn integrate(&self, tw: &Twist2, dt: Fixed) -> Pose2 {
        self.compose(&Pose2::exp(&tw.scale(dt)))
    }

    /// Re-projects the rotation onto the unit circle.
    pub fn renormalize(&self) -> Pose2 {
        Pose2 {
            rot: self.rot.renormalize(),
            t: self.t,
        }
    }
}

impl PartialEq for Pose2 {
    fn eq(&self, o: &Self) -> bool {
        self.rot == o.rot && self.t == o.t
    }
}
impl fmt::Debug for Pose2 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Pose2({:?}, {:?})", self.rot, self.t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::{frac_pi_2, pi, wrap_angle};

    fn near(a: Fixed, b: Fixed, tol: i32) -> bool {
        (a.to_raw() - b.to_raw()).abs() <= tol
    }
    fn fx(v: i32) -> Fixed {
        Fixed::from_int(v)
    }

    #[test]
    fn pose_inverse_is_identity() {
        let p = Pose2::new(fx(3), fx(-2), Fixed::from_raw(40_000));
        let q = p.compose(&p.inverse());
        assert!(near(q.t.x, zero(), 200) && near(q.t.y, zero(), 200));
        assert!(near(q.rot.s, zero(), 100));
    }

    #[test]
    fn transform_point_roundtrip() {
        let p = Pose2::new(fx(1), fx(2), frac_pi_2());
        let v = Vec2::new(fx(4), fx(-1));
        let r = p.inverse_transform_point(p.transform_point(v));
        assert!(near(r.x, v.x, 200) && near(r.y, v.y, 200));
    }

    #[test]
    fn exp_log_roundtrip() {
        let tw = Twist2::new(fx(1), Fixed::from_raw(20_000), Fixed::from_raw(30_000));
        let back = Pose2::exp(&tw).log().unwrap();
        assert!(near(back.vx, tw.vx, 600));
        assert!(near(back.vy, tw.vy, 600));
        assert!(near(back.w, tw.w, 100));
    }

    #[test]
    fn integrate_straight_line() {
        let p = Pose2::identity().integrate(&Twist2::new(fx(2), zero(), zero()), fx(3));
        assert!(near(p.t.x, fx(6), 10) && near(p.t.y, zero(), 10));
    }

    #[test]
    fn wrap_angle_works() {
        assert!(near(
            wrap_angle(pi() + Fixed::from_raw(1_000)),
            Fixed::from_raw(1_000) - pi(),
            5
        ));
    }
}
