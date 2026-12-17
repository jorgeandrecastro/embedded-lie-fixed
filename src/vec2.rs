use core::fmt;
use core::ops::{Add, Neg, Sub};
use embedded_trig_fixed::Fixed;

use crate::util::zero;

/// 2D vector in Q16.16.
#[derive(Clone, Copy)]
pub struct Vec2 {
    pub x: Fixed,
    pub y: Fixed,
}

impl Vec2 {
    pub const fn new(x: Fixed, y: Fixed) -> Self {
        Self { x, y }
    }
    pub fn zero() -> Self {
        Self::new(zero(), zero())
    }
    pub fn dot(&self, o: &Vec2) -> Fixed {
        self.x * o.x + self.y * o.y
    }
    /// 2D cross product (z component).
    pub fn cross(&self, o: &Vec2) -> Fixed {
        self.x * o.y - self.y * o.x
    }
    pub fn scale(&self, k: Fixed) -> Vec2 {
        Vec2::new(self.x * k, self.y * k)
    }
    pub fn norm_squared(&self) -> Fixed {
        self.dot(self)
    }
}

impl Add for Vec2 {
    type Output = Vec2;
    fn add(self, o: Vec2) -> Vec2 {
        Vec2::new(self.x + o.x, self.y + o.y)
    }
}
impl Sub for Vec2 {
    type Output = Vec2;
    fn sub(self, o: Vec2) -> Vec2 {
        Vec2::new(self.x - o.x, self.y - o.y)
    }
}
impl Neg for Vec2 {
    type Output = Vec2;
    fn neg(self) -> Vec2 {
        Vec2::new(-self.x, -self.y)
    }
}
impl PartialEq for Vec2 {
    fn eq(&self, o: &Self) -> bool {
        self.x.to_raw() == o.x.to_raw() && self.y.to_raw() == o.y.to_raw()
    }
}
impl fmt::Debug for Vec2 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Vec2(raw {}, {})", self.x.to_raw(), self.y.to_raw())
    }
}
