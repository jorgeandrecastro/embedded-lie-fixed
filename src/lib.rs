//! # embedded-lie-fixed
//!
//! SO(2) and SE(2) rigid-body transforms in Q16.16 fixed-point for `no_std`
//! robots and drones, built on [`embedded-trig-fixed`](https://crates.io/crates/embedded-trig-fixed).
//! No floating point, no heap, no `unsafe`.
//!
//! Cargo features (additive):
//!
//! * `so2` – `Vec2` (2D vector) and `Rot2` (SO(2) rotation stored as `(cos, sin)`)
//! * `se2` (default, implies `so2`) – `Pose2` (SE(2) pose) and `Twist2` (se(2) tangent vector)
//! * `so3` – `Vec3` and `Rot3` (SO(3) rotation as a unit quaternion, Euler conversion, slerp)
//! * `se3` (default, implies `so3`) – `Pose3` (SE(3) pose) and `Twist3` (se(3) tangent vector)
//!
//! ```
//! # #[cfg(feature = "se2")] {
//! use embedded_lie_fixed::{Fixed, Pose2};
//!
//! let p = Pose2::new(Fixed::from_int(1), Fixed::from_int(2), Fixed::from_raw(102_944)); // pi/2
//! let q = p.compose(&p.inverse());
//! assert!(q.t.x.to_raw().abs() < 200 && q.t.y.to_raw().abs() < 200);
//! # }
//! ```
#![no_std]
#![forbid(unsafe_code)]

#[cfg(not(any(feature = "so2", feature = "so3")))]
compile_error!("embedded-lie-fixed: enable at least one of `so2`, `so3` (`se2`/`se3` imply them)");

#[cfg(feature = "se2")]
mod pose2;
#[cfg(feature = "se3")]
mod pose3;
#[cfg(feature = "so2")]
mod rot2;
#[cfg(feature = "so3")]
mod rot3;
mod util;
#[cfg(feature = "so2")]
mod vec2;
#[cfg(feature = "so3")]
mod vec3;

pub use embedded_trig_fixed::Fixed;
#[cfg(feature = "se2")]
pub use pose2::{Pose2, Twist2};
#[cfg(feature = "se3")]
pub use pose3::{Pose3, Twist3};
#[cfg(feature = "so2")]
pub use rot2::Rot2;
#[cfg(feature = "so3")]
pub use rot3::Rot3;
#[cfg(feature = "se2")]
pub use util::LieError;
pub use util::{frac_pi_2, pi, tau, wrap_angle, FRAC_PI_2_RAW, PI_RAW, TAU_RAW};
#[cfg(feature = "so2")]
pub use vec2::Vec2;
#[cfg(feature = "so3")]
pub use vec3::Vec3;
