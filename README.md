# embedded-lie-fixed

[![Crates.io](https://img.shields.io/crates/v/embedded-lie-fixed.svg)](https://crates.io/crates/embedded-lie-fixed)
[![Docs.rs](https://docs.rs/embedded-lie-fixed/badge.svg)](https://docs.rs/embedded-lie-fixed)
[![CI](https://github.com/jorgeandrecastro/embedded-lie-fixed/actions/workflows/ci.yml/badge.svg)](https://github.com/jorgeandrecastro/embedded-lie-fixed/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)
![no_std](https://img.shields.io/badge/no__std-yes-green.svg)

> SO(2), SE(2), SO(3) and SE(3) rigid-body transforms in Q16.16 fixed-point for `no_std` robots and drones, on targets without an FPU.

Pure Rust, `#![no_std]`, `#![forbid(unsafe_code)]`, integer arithmetic only. Built on
[`embedded-trig-fixed`](https://crates.io/crates/embedded-trig-fixed) and designed for
FPU-less MCUs (Cortex-M0/M0+ such as the RP2040, AVR, RISC-V without the F extension).

## Features

- `Vec2`: 2D vector (add, sub, neg, dot, cross, scale).
- `Rot2` (SO(2)): stored as `(cos, sin)`; compose, inverse, rotate, `exp`/`log`, `renormalize`.
- `Pose2` (SE(2)): compose, inverse, `between`, point transforms, `exp`/`log`.
- `Twist2`: se(2) tangent vector `(vx, vy, w)`.
- `Pose2::integrate`: dead-reckoning / odometry update from a body-frame twist.
- `wrap_angle`: wraps radians into `(-pi, pi]`.
- `Vec3`: 3D vector (add, sub, neg, dot, cross, scale, exact integer `norm`).
- `Rot3` (SO(3)): unit quaternion; axis-angle and Euler (ZYX) conversion, compose, inverse, rotate,
  `exp`/`log`, `slerp`, `renormalize`, and `integrate` for gyro integration.
- `Pose3` (SE(3)): compose, inverse, `between`, point transforms, `exp`/`log`, `integrate`.
- `Twist3`: se(3) tangent vector `(v, w)`.
- Saturating arithmetic inherited from `Fixed`; fallible functions return `Result<_, LieError>`.

## Installation

```toml
[dependencies]
embedded-lie-fixed = "0.1"   # default: SE(2) + SE(3) (and SO(2) + SO(3))
# embedded-lie-fixed = { version = "0.1", default-features = false, features = ["so3"] }  # SO(3) only
```

## Cargo features

Features are additive.

| Feature | Default | Provides |
|---------|---------|----------|
| `so2`   | via `se2` | `Vec2`, `Rot2`, `wrap_angle` |
| `se2`   | yes | `Pose2`, `Twist2`, `LieError` (implies `so2`) |
| `so3`   | via `se3` | `Vec3`, `Rot3` |
| `se3`   | yes | `Pose3`, `Twist3` (implies `so3`) |

Enable at least one of `so2` / `so3`.

## Usage

```rust
use embedded_lie_fixed::{Fixed, Pose2, Twist2, Vec2};

// Differential-drive odometry: 0.5 m/s forward, 0.2 rad/s yaw, 10 ms step.
let mut pose = Pose2::identity();
let twist = Twist2::new(Fixed::from_raw(32_768), Fixed::from_raw(0), Fixed::from_raw(13_107));
let dt = Fixed::from_raw(655);
for i in 0..100 {
    pose = pose.integrate(&twist, dt);
    if i % 16 == 0 {
        pose = pose.renormalize(); // curb quantization drift
    }
}

// Express a lidar point (robot frame) in the world frame.
let world = pose.transform_point(Vec2::new(Fixed::from_int(1), Fixed::from_int(0)));
```

### Drone example

```rust
use embedded_lie_fixed::{Fixed, Pose3, Rot3, Twist3, Vec3};

let mut pose = Pose3::identity();
let gyro = Vec3::new(Fixed::from_raw(0), Fixed::from_raw(0), Fixed::from_raw(6_554)); // 0.1 rad/s yaw
let vel = Vec3::new(Fixed::from_int(1), Fixed::from_raw(0), Fixed::from_raw(0));      // 1 m/s forward
let dt = Fixed::from_raw(655);                                                         // 10 ms
for i in 0..1000 {
    pose = pose.integrate(&Twist3::new(vel, gyro), dt);
    if i % 16 == 0 {
        pose = pose.renormalize();
    }
}
let (_roll, _pitch, _yaw) = pose.rot.to_euler();
```

## Q16.16 notes

Values are `raw / 65536` (range about +/-32768, resolution about 1.5e-5). Angles are in radians.
Rotations accumulate rounding error when composed repeatedly: call `renormalize()` periodically.
Accuracy is bounded by `embedded-trig-fixed` (about 2e-5 for sin/cos, about 1e-5 for atan2).

## 3D conventions

- `Vec3` uses `(x, y, z)` components; `Rot3` stores quaternions as `(w, x, y, z)`.
- Euler angles use the aerospace ZYX convention: roll about X, pitch about Y, then yaw about Z.
- `Pose3` maps points from its local/body frame to its parent/world frame. Composition `a.compose(&b)`
  applies `b` first, then `a`.
- `Twist3` velocities are expressed in the body frame. `Pose3::integrate` takes `dt` in seconds;
  choose consistent units for linear velocity and translation (for example, m/s and m).
- Angles and angular velocities are in radians and radians/second. `Rot3::from_axis_angle`
  requires a unit-length axis.
- Rotations are expected to be unit quaternions. Re-normalize periodically after repeated
  composition or integration to limit fixed-point drift.

## License

Licensed under either of

- MIT license ([LICENSE-MIT](LICENSE-MIT) or <http://opensource.org/licenses/MIT>)
- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or <http://www.apache.org/licenses/LICENSE-2.0>)

at your option.

## About

Developed by Jorge Andre Castro.
