use core::fmt;
use embedded_trig_fixed::{asin, atan2, sin_cos, Fixed};

use crate::util::{div, zero};
use crate::vec3::Vec3;

/// SO(3) rotation stored as a unit quaternion `w + xi + yj + zk` in Q16.16.
#[derive(Clone, Copy)]
pub struct Rot3 {
    pub w: Fixed,
    pub x: Fixed,
    pub y: Fixed,
    pub z: Fixed,
}

#[inline]
fn dbl(a: Fixed) -> Fixed {
    a + a
}

impl Rot3 {
    pub fn identity() -> Self {
        Self {
            w: Fixed::ONE,
            x: zero(),
            y: zero(),
            z: zero(),
        }
    }

    /// Rotation of `angle` radians about a **unit** `axis`.
    pub fn from_axis_angle(axis: Vec3, angle: Fixed) -> Self {
        let half = Fixed::from_raw(angle.to_raw() / 2);
        let (s, c) = sin_cos(half);
        Self {
            w: c,
            x: axis.x * s,
            y: axis.y * s,
            z: axis.z * s,
        }
    }

    /// Builds a rotation from aerospace ZYX Euler angles (radians):
    /// roll about X, pitch about Y, yaw about Z.
    pub fn from_euler(roll: Fixed, pitch: Fixed, yaw: Fixed) -> Self {
        let h = |a: Fixed| Fixed::from_raw(a.to_raw() / 2);
        let (sr, cr) = sin_cos(h(roll));
        let (sp, cp) = sin_cos(h(pitch));
        let (sy, cy) = sin_cos(h(yaw));
        Self {
            w: cr * cp * cy + sr * sp * sy,
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy,
        }
    }

    /// Returns `(roll, pitch, yaw)` in radians (ZYX convention). Pitch is in `[-pi/2, pi/2]`.
    pub fn to_euler(&self) -> (Fixed, Fixed, Fixed) {
        let one = Fixed::ONE;
        let roll = atan2(
            dbl(self.w * self.x + self.y * self.z),
            one - dbl(self.x * self.x + self.y * self.y),
        )
        .unwrap_or_else(|_| zero());
        let sinp = dbl(self.w * self.y - self.z * self.x)
            .to_raw()
            .clamp(-65_536, 65_536);
        let pitch = asin(Fixed::from_raw(sinp)).unwrap_or_else(|_| zero());
        let yaw = atan2(
            dbl(self.w * self.z + self.x * self.y),
            one - dbl(self.y * self.y + self.z * self.z),
        )
        .unwrap_or_else(|_| zero());
        (roll, pitch, yaw)
    }

    /// Hamilton product `self * other` (apply `other` first, then `self`).
    pub fn compose(&self, o: &Rot3) -> Rot3 {
        Rot3 {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }

    /// Inverse (conjugate of a unit quaternion).
    pub fn inverse(&self) -> Rot3 {
        Rot3 {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    /// Rotates a vector: `v + w*t + u x t` with `t = 2 (u x v)`.
    pub fn rotate(&self, v: Vec3) -> Vec3 {
        let u = Vec3::new(self.x, self.y, self.z);
        let t = u.cross(&v);
        let t = t + t;
        v + t.scale(self.w) + u.cross(&t)
    }

    /// One Newton step to pull the quaternion back to unit norm.
    /// Call it every few compositions or gyro integrations to stop quantization drift.
    pub fn renormalize(&self) -> Rot3 {
        let n2 = self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z;
        let k = Fixed::from_raw((3 * 65_536 - n2.to_raw()) / 2);
        Rot3 {
            w: self.w * k,
            x: self.x * k,
            y: self.y * k,
            z: self.z * k,
        }
    }

    /// Exponential map: rotation vector (axis * angle, radians) -> rotation.
    pub fn exp(omega: &Vec3) -> Rot3 {
        let th = omega.norm();
        let half = Fixed::from_raw(th.to_raw() / 2);
        let (s, c) = sin_cos(half);
        // k = sin(theta/2) / theta, ~ 1/2 - theta^2/48 near zero
        let k = if th.to_raw() < 1_024 {
            Fixed::from_raw(32_768 - (th * th).to_raw() / 48)
        } else {
            div(s, th).unwrap_or_else(|| Fixed::from_raw(32_768))
        };
        Rot3 {
            w: c,
            x: omega.x * k,
            y: omega.y * k,
            z: omega.z * k,
        }
    }

    /// Logarithm map: rotation -> rotation vector (shortest path, angle in `[0, pi]`).
    pub fn log(&self) -> Vec3 {
        let (w, v) = if self.w.to_raw() < 0 {
            (-self.w, Vec3::new(-self.x, -self.y, -self.z))
        } else {
            (self.w, Vec3::new(self.x, self.y, self.z))
        };
        let vn = v.norm();
        let two = Fixed::from_int(2);
        let k = if vn.to_raw() < 1_024 {
            div(two, w).unwrap_or(two)
        } else {
            let th = dbl(atan2(vn, w).unwrap_or_else(|_| zero()));
            div(th, vn).unwrap_or(two)
        };
        v.scale(k)
    }

    /// Integrates a body-frame angular rate (rad/s) over `dt` seconds (gyro integration).
    pub fn integrate(&self, omega: &Vec3, dt: Fixed) -> Rot3 {
        self.compose(&Rot3::exp(&omega.scale(dt)))
    }

    /// Spherical linear interpolation, `t` in `[0, 1]`.
    pub fn slerp(&self, other: &Rot3, t: Fixed) -> Rot3 {
        let delta = self.inverse().compose(other).log();
        self.compose(&Rot3::exp(&delta.scale(t)))
    }
}

impl PartialEq for Rot3 {
    fn eq(&self, o: &Self) -> bool {
        self.w.to_raw() == o.w.to_raw()
            && self.x.to_raw() == o.x.to_raw()
            && self.y.to_raw() == o.y.to_raw()
            && self.z.to_raw() == o.z.to_raw()
    }
}
impl fmt::Debug for Rot3 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Rot3(w {}, x {}, y {}, z {} raw)",
            self.w.to_raw(),
            self.x.to_raw(),
            self.y.to_raw(),
            self.z.to_raw()
        )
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
    fn rotate_x_axis_about_z() {
        let q = Rot3::from_axis_angle(v3(0, 0, 65_536), frac_pi_2());
        let v = q.rotate(v3(65_536, 0, 0));
        assert!(near(v.x, r(0), 300) && near(v.y, r(65_536), 300) && near(v.z, r(0), 300));
    }

    #[test]
    fn compose_inverse_is_identity() {
        let q = Rot3::from_euler(r(20_000), r(10_000), r(-30_000));
        let i = q.compose(&q.inverse());
        assert!(near(i.w, Fixed::ONE, 100));
        assert!(near(i.x, r(0), 100) && near(i.y, r(0), 100) && near(i.z, r(0), 100));
    }

    #[test]
    fn euler_roundtrip() {
        let (a, b, c) = (r(20_000), r(13_000), r(-32_000));
        let (ra, rb, rc) = Rot3::from_euler(a, b, c).to_euler();
        assert!(near(ra, a, 800) && near(rb, b, 800) && near(rc, c, 800));
    }

    #[test]
    fn exp_log_roundtrip() {
        let w = v3(20_000, -13_000, 32_000);
        let back = Rot3::exp(&w).log();
        assert!(near(back.x, w.x, 400) && near(back.y, w.y, 400) && near(back.z, w.z, 400));
    }

    #[test]
    fn slerp_halfway() {
        let a = Rot3::identity();
        let b = Rot3::from_axis_angle(v3(0, 0, 65_536), frac_pi_2());
        let m = a.slerp(&b, r(32_768));
        let v = m.rotate(v3(65_536, 0, 0)); // 45 degrees
        assert!(near(v.x, r(46_341), 600) && near(v.y, r(46_341), 600));
    }

    #[test]
    fn norm_is_exact() {
        assert_eq!(v3(3 * 65_536, 4 * 65_536, 0).norm().to_raw(), 5 * 65_536);
    }
}
