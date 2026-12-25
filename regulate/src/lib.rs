//! Feedback control in Rust, written the way the math is written.
//!
//! Controllers only ever see the plant through its model and its measurements, and never know
//! what vehicle or process they are driving. Building blocks (a PID loop, a feedforward term, a
//! gain schedule, a compensator) compose by plain function calls, so a cascaded attitude loop and
//! a temperature loop are written the same way. The core is `no_std`, allocation-free and
//! panic-free, so one API runs from a desktop simulation to a flight controller.
//!
//! **Status:** 0.7, tiers 1 to 3. Every tier in the README roadmap is in place, from
//! [`pid::Pid`] and the [`loops`] structures through state feedback in `linear` to geometric,
//! sliding mode, INDI and allocation control. MPC comes after 1.0. The [`Controller`] trait is
//! frozen for 1.0; the rest of the API may change between minor versions before 1.0.
//!
//! Modules, grouped by roadmap tier. Those marked with an asterisk need the `std` or `libm`
//! feature, for nalgebra's `RealField` or for $\tan$:
//!
//! - Tier 1: [`pid`], [`loops`] (cascade, heading, feedforward, gain scheduling)
//! - Tier 2: `linear`* (state-space models with zero-order-hold discretization, DARE, LQR, LQI
//!   and pole placement), `compensator`* (filters, lead-lag, notch)
//! - Tier 3: `geometric`* (attitude control on SO(3), pose and translational control on SE(3),
//!   pointing references), [`nonlinear`] (sliding mode; INDI*), `allocation`* (pseudo-inverse,
//!   redistribution, weighted least squares), and [`mpc`] after v1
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
#[cfg(any(feature = "std", feature = "libm"))]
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
