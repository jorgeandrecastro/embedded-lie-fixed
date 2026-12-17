use core::fmt;
use embedded_trig_fixed::{sin_cos, Fixed};

use crate::rot3::Rot3;
use crate::util::div;
use crate::vec3::Vec3;

/// se(3) tangent vector: body-frame linear velocity `v` and angular velocity `w`.
#[derive(Clone, Copy)]
pub struct Twist3 {
    pub v: Vec3,
    pub w: Vec3,
}

impl Twist3 {
    pub const fn new(v: Vec3, w: Vec3) -> Self {
        Self { v, w }
    }
    /// Scales the twist, e.g. by a time step `dt`.
    pub fn scale(&self, k: Fixed) -> Twist3 {
        Twist3::new(self.v.scale(k), self.w.scale(k))
    }
}

impl fmt::Debug for Twist3 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Twist3(v {:?}, w {:?})", self.v, self.w)
    }
}

/// SE(3) pose: rotation (unit quaternion) + translation, in Q16.16.
#[derive(Clone, Copy)]
pub struct Pose3 {
    pub rot: Rot3,
    pub t: Vec3,
}

const HALF_X: i32 = 32_768; // x < 0.5 -> use series

/// `B = (1 - cos th) / th^2` and `C = (th - sin th) / th^3`, series near zero.
fn bc(x: Fixed, th: Fixed) -> (Fixed, Fixed) {
    if x.to_raw() < HALF_X {
        let x2 = x * x;
        let b = Fixed::from_raw(32_768) - x * Fixed::from_raw(2_731) + x2 * Fixed::from_raw(91);
        let c = Fixed::from_raw(10_923) - x * Fixed::from_raw(546) + x2 * Fixed::from_raw(13);
        (b, c)
    } else {
        let (s, co) = sin_cos(th);
        let b = div(Fixed::ONE - co, x).unwrap_or_else(|| Fixed::from_raw(32_768));
        let c = div(th - s, x * th).unwrap_or_else(|| Fixed::from_raw(10_923));
        (b, c)
    }
}

impl Pose3 {
    pub fn identity() -> Self {
        Self {
            rot: Rot3::identity(),
            t: Vec3::zero(),
        }
    }

    pub fn new(rot: Rot3, t: Vec3) -> Self {
        Self { rot, t }
    }

    /// Group composition `self * other` (apply `other` first, then `self`).
    pub fn compose(&self, other: &Pose3) -> Pose3 {
        Pose3 {
            rot: self.rot.compose(&other.rot),
            t: self.t + self.rot.rotate(other.t),
        }
    }

    pub fn inverse(&self) -> Pose3 {
        let r = self.rot.inverse();
        Pose3 {
            rot: r,
            t: -r.rotate(self.t),
        }
    }

    /// Relative pose `self^-1 * other`.
    pub fn between(&self, other: &Pose3) -> Pose3 {
        self.inverse().compose(other)
    }

    /// Transforms a point from the local (body) frame to the parent (world) frame.
    pub fn transform_point(&self, p: Vec3) -> Vec3 {
        self.rot.rotate(p) + self.t
    }

    /// Transforms a point from the parent frame to the local frame.
    pub fn inverse_transform_point(&self, p: Vec3) -> Vec3 {
        self.rot.inverse().rotate(p - self.t)
    }

    /// Exponential map se(3) -> SE(3).
    pub fn exp(tw: &Twist3) -> Pose3 {
        let x = tw.w.dot(&tw.w);
        let th = tw.w.norm();
        let (b, c) = bc(x, th);
        let wxv = tw.w.cross(&tw.v);
        let wwxv = tw.w.cross(&wxv);
        Pose3 {
            rot: Rot3::exp(&tw.w),
            t: tw.v + wxv.scale(b) + wwxv.scale(c),
        }
    }

    /// Logarithm map SE(3) -> se(3) (angle in `[0, pi]`).
    pub fn log(&self) -> Twist3 {
        let w = self.rot.log();
        let x = w.dot(&w);
        let th = w.norm();
        // D = (1 - A / (2B)) / th^2, with A = sin(th)/th, B = (1 - cos th)/th^2
        let d = if x.to_raw() < 32_768 {
            Fixed::from_raw(5_461) + x * Fixed::from_raw(91)
        } else {
            let (s, c) = sin_cos(th);
            let a = div(s, th).unwrap_or(Fixed::ONE);
            let b = div(Fixed::ONE - c, x).unwrap_or_else(|| Fixed::from_raw(32_768));
            let ratio = div(a, b + b).unwrap_or(Fixed::ONE);
            div(Fixed::ONE - ratio, x).unwrap_or_else(|| Fixed::from_raw(5_461))
        };
        let wxt = w.cross(&self.t);
        let wwxt = w.cross(&wxt);
        let v = self.t - wxt.scale(Fixed::from_raw(32_768)) + wwxt.scale(d);
        Twist3::new(v, w)
    }

    /// Integrates a body-frame twist over `dt` seconds (dead reckoning / IMU + odometry).
    pub fn integrate(&self, tw: &Twist3, dt: Fixed) -> Pose3 {
        self.compose(&Pose3::exp(&tw.scale(dt)))
    }

    /// Re-projects the rotation onto the unit quaternion sphere.
    pub fn renormalize(&self) -> Pose3 {
        Pose3 {
            rot: self.rot.renormalize(),
            t: self.t,
        }
    }
}

impl PartialEq for Pose3 {
    fn eq(&self, o: &Self) -> bool {
        self.rot == o.rot && self.t == o.t
    }
}
impl fmt::Debug for Pose3 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Pose3({:?}, {:?})", self.rot, self.t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::frac_pi_2;

    fn near(a: Fixed, b: Fixed, tol: i32) -> bool {
        (a.to_raw() - b.to_raw()).abs() <= tol
    }
    fn r(v: i32) -> Fixed {
        Fixed::from_raw(v)
    }
    fn v3(x: i32, y: i32, z: i32) -> Vec3 {
        Vec3::new(r(x), r(y), r(z))
    }

    #[test]
    fn inverse_is_identity() {
        let p = Pose3::new(
            Rot3::from_euler(r(20_000), r(-10_000), r(30_000)),
            v3(3 * 65_536, -65_536, 2 * 65_536),
        );
        let q = p.compose(&p.inverse());
        assert!(near(q.t.x, r(0), 400) && near(q.t.y, r(0), 400) && near(q.t.z, r(0), 400));
        assert!(near(q.rot.w, Fixed::ONE, 150));
    }

    #[test]
    fn transform_point_roundtrip() {
        let p = Pose3::new(
            Rot3::from_euler(r(10_000), r(20_000), frac_pi_2()),
            v3(65_536, 2 * 65_536, 3 * 65_536),
        );
        let v = v3(4 * 65_536, -65_536, 32_768);
        let back = p.inverse_transform_point(p.transform_point(v));
        assert!(near(back.x, v.x, 400) && near(back.y, v.y, 400) && near(back.z, v.z, 400));
    }

    #[test]
    fn exp_log_roundtrip_small_and_large_angle() {
        for w in [v3(5_000, -3_000, 8_000), v3(40_000, -30_000, 60_000)] {
            let tw = Twist3::new(v3(65_536, 20_000, -30_000), w);
            let back = Pose3::exp(&tw).log();
            assert!(
                near(back.v.x, tw.v.x, 1_500)
                    && near(back.v.y, tw.v.y, 1_500)
                    && near(back.v.z, tw.v.z, 1_500)
            );
            assert!(
                near(back.w.x, tw.w.x, 600)
                    && near(back.w.y, tw.w.y, 600)
                    && near(back.w.z, tw.w.z, 600)
            );
        }
    }

    #[test]
    fn integrate_straight_line() {
        let tw = Twist3::new(v3(2 * 65_536, 0, 0), Vec3::zero());
        let p = Pose3::identity().integrate(&tw, Fixed::from_int(3));
        assert!(
            near(p.t.x, Fixed::from_int(6), 20) && near(p.t.y, r(0), 20) && near(p.t.z, r(0), 20)
        );
    }
}
