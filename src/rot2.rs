use core::fmt;
use embedded_trig_fixed::{atan2, sin_cos, Fixed};

use crate::util::{wrap_angle, zero};
use crate::vec2::Vec2;

/// SO(2) rotation stored as `(cos, sin)` in Q16.16.
#[derive(Clone, Copy)]
pub struct Rot2 {
    pub c: Fixed,
    pub s: Fixed,
}

impl Rot2 {
    pub fn identity() -> Self {
        Self {
            c: Fixed::ONE,
            s: zero(),
        }
    }

    /// Builds a rotation from an angle in radians.
    pub fn from_angle(theta: Fixed) -> Self {
        let (s, c) = sin_cos(theta);
        Self { c, s }
    }

    /// Angle in `(-pi, pi]`.
    pub fn angle(&self) -> Fixed {
        atan2(self.s, self.c).unwrap_or_else(|_| zero())
    }

    /// Group composition `self * other`.
    pub fn compose(&self, o: &Rot2) -> Rot2 {
        Rot2 {
            c: self.c * o.c - self.s * o.s,
            s: self.s * o.c + self.c * o.s,
        }
    }

    pub fn inverse(&self) -> Rot2 {
        Rot2 {
            c: self.c,
            s: -self.s,
        }
    }

    /// Rotates a vector.
    pub fn rotate(&self, v: Vec2) -> Vec2 {
        Vec2::new(self.c * v.x - self.s * v.y, self.s * v.x + self.c * v.y)
    }

    /// One Newton step to pull `(c, s)` back onto the unit circle.
    /// Call it every few compositions to stop quantization drift.
    pub fn renormalize(&self) -> Rot2 {
        let n2 = self.c * self.c + self.s * self.s;
        let k = Fixed::from_raw((3 * 65_536 - n2.to_raw()) / 2);
        Rot2 {
            c: self.c * k,
            s: self.s * k,
        }
    }

    /// Exponential map (angle -> rotation).
    pub fn exp(theta: Fixed) -> Rot2 {
        Self::from_angle(theta)
    }

    /// Logarithm map (rotation -> wrapped angle).
    pub fn log(&self) -> Fixed {
        wrap_angle(self.angle())
    }
}

impl PartialEq for Rot2 {
    fn eq(&self, o: &Self) -> bool {
        self.c.to_raw() == o.c.to_raw() && self.s.to_raw() == o.s.to_raw()
    }
}
impl fmt::Debug for Rot2 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Rot2(cos raw {}, sin raw {})",
            self.c.to_raw(),
            self.s.to_raw()
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compose_inverse_is_identity() {
        let r = Rot2::from_angle(Fixed::from_raw(30_000));
        let i = r.compose(&r.inverse());
        assert!((i.c.to_raw() - 65_536).abs() < 50 && i.s.to_raw().abs() < 50);
    }

    #[test]
    fn angle_roundtrip() {
        let a = Fixed::from_raw(20_000);
        assert!((Rot2::from_angle(a).angle().to_raw() - a.to_raw()).abs() < 60);
    }
}
