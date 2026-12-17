use core::fmt;
use core::ops::{Add, Neg, Sub};
use embedded_trig_fixed::Fixed;

use crate::util::{isqrt, zero};

/// 3D vector in Q16.16.
#[derive(Clone, Copy)]
pub struct Vec3 {
    pub x: Fixed,
    pub y: Fixed,
    pub z: Fixed,
}

impl Vec3 {
    pub const fn new(x: Fixed, y: Fixed, z: Fixed) -> Self {
        Self { x, y, z }
    }
    pub fn zero() -> Self {
        Self::new(zero(), zero(), zero())
    }
    pub fn dot(&self, o: &Vec3) -> Fixed {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn cross(&self, o: &Vec3) -> Vec3 {
        Vec3::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    pub fn scale(&self, k: Fixed) -> Vec3 {
        Vec3::new(self.x * k, self.y * k, self.z * k)
    }
    pub fn norm_squared(&self) -> Fixed {
        self.dot(self)
    }
    /// Euclidean norm, computed exactly in integer arithmetic (no overflow of the intermediate sum).
    pub fn norm(&self) -> Fixed {
        let sq = |v: Fixed| {
            let a = v.to_raw().unsigned_abs() as u64;
            a * a
        };
        let n = sq(self.x)
            .saturating_add(sq(self.y))
            .saturating_add(sq(self.z));
        let r = isqrt(n).min(i32::MAX as u64);
        Fixed::from_raw(r as i32)
    }
}

impl Add for Vec3 {
    type Output = Vec3;
    fn add(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl Sub for Vec3 {
    type Output = Vec3;
    fn sub(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Neg for Vec3 {
    type Output = Vec3;
    fn neg(self) -> Vec3 {
        Vec3::new(-self.x, -self.y, -self.z)
    }
}
impl PartialEq for Vec3 {
    fn eq(&self, o: &Self) -> bool {
        self.x.to_raw() == o.x.to_raw()
            && self.y.to_raw() == o.y.to_raw()
            && self.z.to_raw() == o.z.to_raw()
    }
}
impl fmt::Debug for Vec3 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Vec3(raw {}, {}, {})",
            self.x.to_raw(),
            self.y.to_raw(),
            self.z.to_raw()
        )
    }
}
