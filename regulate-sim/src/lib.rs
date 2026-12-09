//! Desktop closed-loop simulation for `regulate` (unpublished).
//!
//! The planned home of plant models, scenarios, disturbance and noise injection, and the
//! performance metrics every controller is verified against: rise time, overshoot, settling time,
//! integrated absolute error, control effort and stability margins. It needs `std` and never
//! ships, so simulation dependencies stay out of the core crate's tree.
//!
//! - [`plant`]: canonical plants (first-order lag, mass-spring-damper, DC motor, double
//!   integrator) and a fixed-step RK4 integrator.
//! - [`metrics`]: step-response metrics (rise time, overshoot, settling time, steady-state
//!   error).
//!
//! It re-exports the core so examples can depend on one crate.
//!
//! # Examples
//!
//! ```
//! use regulate_sim::regulate::ControlError;
//!
//! assert_eq!(ControlError::NonFinite.to_string(), "non-finite value encountered");
//! ```

pub mod metrics;
pub mod plant;

/// Re-export of the core control crate that the simulator drives.
pub use regulate;
