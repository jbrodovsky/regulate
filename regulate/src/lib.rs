//! Feedback control in Rust, written the way the math is written.
//!
//! Controllers only ever see the plant through its model and its measurements, and never know
//! what vehicle or process they are driving. Building blocks (a PID loop, a feedforward term, a
//! gain schedule, a compensator) compose by plain function calls, so a cascaded attitude loop and
//! a temperature loop are written the same way. The core is `no_std`, allocation-free and
//! panic-free, so one API runs from a desktop simulation to a flight controller.
//!
//! **Status:** 0.3, tiers 1 and 2. The [`Controller`] trait, [`pid::Pid`], the [`loops`]
//! structures (cascade, feedforward, gain scheduling), the lead-lag and notch compensators, and
//! `linear` (state-space models, DARE, LQR, LQI and pole placement) are in place; further
//! controllers arrive tier by tier, as laid out in the README roadmap.
//! The API may change between minor versions before 1.0.
//!
//! Modules, grouped by roadmap tier (the tier 3 modules are still placeholders):
//!
//! - Tier 1: [`pid`], [`loops`] (cascade, feedforward, gain scheduling)
//! - Tier 2: `linear` (needs `std` or `libm`; state-space models with zero-order-hold
//!   discretization, DARE, LQR, LQI and pole placement), `compensator` (lead-lag, notch;
//!   needs the `std` or `libm` feature)
//! - Tier 3: [`geometric`] (SO(3) and SE(3)), [`nonlinear`] (sliding mode; INDI with `std` or `libm`), `allocation` (needs `std` or `libm`), and
//!   [`mpc`] after v1
//!
//! For design and verification: [`plants`] (the [`plants::Plant`] trait for your own models, a
//! fixed-step RK4 integrator and a few canonical plants) and [`metrics`] (step-response
//! metrics).
//!
//! Shared by every tier: [`controller`] (the [`Controller`] trait), [`real`] (the [`Real`] scalar
//! trait for `f32` and `f64`), [`limits`] ([`OutputLimits`]) and [`error`] (every controller may
//! return a [`ControlError`]).
//!
//! # Examples
//!
//! The control law $u = k_p e$ with $e = r - y$, written as a fallible step that refuses a
//! non-finite measurement instead of commanding the actuator with a NaN:
//!
//! ```
//! use regulate::ControlError;
//!
//! /// u = k_p (r - y)
//! fn proportional(gain: f64, setpoint: f64, measurement: f64) -> Result<f64, ControlError> {
//!     if !measurement.is_finite() {
//!         return Err(ControlError::NonFinite);
//!     }
//!     let error = setpoint - measurement;
//!     Ok(gain * error)
//! }
//!
//! assert_eq!(proportional(2.0, 1.0, 0.25)?, 1.5);
//! assert_eq!(proportional(2.0, 1.0, f64::NAN), Err(ControlError::NonFinite));
//! # Ok::<(), ControlError>(())
//! ```
// Tests link `std` so they can assert on `to_string()` and friends in every feature
// combination. The library itself stays `no_std`: the non-test lib target and the bare-metal
// CI build check that.
#![cfg_attr(not(any(feature = "std", test)), no_std)]

#[cfg(any(feature = "std", feature = "libm"))]
pub mod allocation;
#[cfg(any(feature = "std", feature = "libm"))]
pub mod compensator;
pub mod controller;
pub mod error;
pub mod geometric;
pub mod limits;
#[cfg(any(feature = "std", feature = "libm"))]
pub mod linear;
pub mod loops;
pub mod metrics;
pub mod mpc;
pub mod nonlinear;
pub mod pid;
pub mod plants;
pub mod real;

/// Re-export of the trait every controller implements.
pub use controller::Controller;
/// Re-export of the error type returned throughout this crate.
pub use error::ControlError;
/// Re-export of the output limits every actuator-commanding controller carries.
pub use limits::OutputLimits;
/// Re-export of the linear algebra crate in the public API, pinned to the version `regulate`
/// uses, so tier 2 users can name matrix types without a separate dependency.
pub use nalgebra;
/// Re-export of the scalar trait tier 1 controllers are generic over.
pub use real::Real;
