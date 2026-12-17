use embedded_trig_fixed::Fixed;

/// Pi in Q16.16 (raw).
pub const PI_RAW: i32 = 205_887;
/// Pi / 2 in Q16.16 (raw).
pub const FRAC_PI_2_RAW: i32 = 102_944;
/// 2 * Pi in Q16.16 (raw).
pub const TAU_RAW: i32 = 411_775;

/// Pi as a [`Fixed`].
pub fn pi() -> Fixed {
    Fixed::from_raw(PI_RAW)
}
/// Pi / 2 as a [`Fixed`].
pub fn frac_pi_2() -> Fixed {
    Fixed::from_raw(FRAC_PI_2_RAW)
}
/// 2 * Pi as a [`Fixed`].
pub fn tau() -> Fixed {
    Fixed::from_raw(TAU_RAW)
}

#[cfg(feature = "se2")]
/// Errors returned by fallible operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LieError {
    /// A division by zero (or an overflow) occurred.
    DivisionByZero,
}

#[cfg(any(feature = "so2", feature = "so3"))]
#[inline]
pub(crate) fn zero() -> Fixed {
    Fixed::from_raw(0)
}

#[cfg(any(feature = "se2", feature = "so3"))]
/// Q16.16 division, saturating, `None` if the divisor is zero.
pub(crate) fn div(a: Fixed, b: Fixed) -> Option<Fixed> {
    let d = b.to_raw() as i64;
    if d == 0 {
        return None;
    }
    let q = ((a.to_raw() as i64) << 16) / d;
    let q = q.clamp(i32::MIN as i64, i32::MAX as i64);
    Some(Fixed::from_raw(q as i32))
}

/// Wraps an angle (radians) into `(-pi, pi]`.
pub fn wrap_angle(a: Fixed) -> Fixed {
    let mut r = a.to_raw() % TAU_RAW;
    if r > PI_RAW {
        r -= TAU_RAW;
    } else if r <= -PI_RAW {
        r += TAU_RAW;
    }
    Fixed::from_raw(r)
}

#[cfg(feature = "se2")]
/// Returns `(sin(w)/w, (1 - cos(w))/w)`, with a Taylor expansion near zero.
pub(crate) fn sinc_cosc(w: Fixed) -> Option<(Fixed, Fixed)> {
    if w.to_raw().abs() < 1_024 {
        // sin(w)/w ~ 1 - w^2/6 ; (1-cos(w))/w ~ w/2
        let w2 = w * w;
        let a = Fixed::from_raw(65_536 - w2.to_raw() / 6);
        let b = Fixed::from_raw(w.to_raw() / 2);
        return Some((a, b));
    }
    let (s, c) = embedded_trig_fixed::sin_cos(w);
    let a = div(s, w)?;
    let b = div(Fixed::from_raw(65_536) - c, w)?;
    Some((a, b))
}

/// Integer square root (floor) of a `u64`, no multiplication or division.
#[cfg(feature = "so3")]
pub(crate) fn isqrt(n: u64) -> u64 {
    let mut x = n;
    let mut r = 0u64;
    let mut bit = 1u64 << 62;
    while bit > n {
        bit >>= 2;
    }
    while bit != 0 {
        if x >= r + bit {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    r
}
