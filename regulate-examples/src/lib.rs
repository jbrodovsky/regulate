//! The shared parts of `regulate`'s worked examples.
//!
//! The library crate holds only generic controllers. Everything specific lives here: the plants
//! the examples control, their designs, and the harness that simulates, measures and draws them.
//!
//! - [`harness`] runs a closed loop, records it as a [`Response`](harness::Response), measures it
//!   and checks it against bounds
//! - [`figure::Figure`] draws the SVG charts of the user guide, when an example runs with
//!   `--figure`
//! - [`dc_motor`] is the motor that the desktop examples and both firmware builds drive
//! - [`cart_pole`], [`aircraft`] and [`furnace`] are the plants of the other worked examples
//! - [`boat`] is the plant of the heading and speed example
//! - [`rigid_body`] is the free-flying body of the attitude, pose, pointing and quadrotor examples
//!
//! Each file in `examples/` runs with `cargo run -p regulate-examples --example <name>` and exits
//! with an error if a result leaves the bounds it states.
//!
//! The default `std` feature covers everything but [`dc_motor`] and [`hold`]. Without it the crate
//! is `no_std`, which is what the firmware in `regulate-examples/firmware` compiles.
//!
//! # Examples
//!
//! A PI controller drives the motor to 50 rad/s:
//!
//! ```
//! use regulate::pid::Pid;
//! use regulate::{ControlError, Controller, OutputLimits};
//! use regulate_examples::dc_motor::HOBBY_MOTOR;
//! use regulate_examples::harness::simulate;
//!
//! let motor = HOBBY_MOTOR.plant()?;
//! let mut controller = Pid::new(HOBBY_MOTOR.pi_gains(0.02)?, OutputLimits::symmetric(12.0)?);
//! let response = simulate(&motor, [0.0; 2], 1e-3, 1_000, |_, state| {
//!     controller.update(&50.0, &state[0], 1e-3)
//! })?;
//! assert!(response.metrics(50.0)?.overshoot < 0.01);
//! # Ok::<(), ControlError>(())
//! ```

#![cfg_attr(not(feature = "std"), no_std)]

use regulate::Real;
use regulate::plants::{Plant, rk4_step};

#[cfg(feature = "std")]
pub mod aircraft;
#[cfg(feature = "std")]
pub mod boat;
#[cfg(feature = "std")]
pub mod cart_pole;
pub mod dc_motor;
#[cfg(feature = "std")]
pub mod figure;
#[cfg(feature = "std")]
pub mod furnace;
#[cfg(feature = "std")]
pub mod harness;
#[cfg(feature = "std")]
pub mod rigid_body;

/// Integrates a plant over one control period with its input held, in $n$ RK4 sub-steps.
///
/// ```math
/// x_{k+1} = \operatorname{RK4}^{n}(x_k, u_k, \Delta t / n)
/// ```
///
/// A digital controller holds its command between updates, while the plant keeps moving. The
/// sub-steps resolve plant dynamics faster than the control period.
///
/// # Arguments
///
/// * `plant` - The plant $\dot{x} = f(x, u)$.
/// * `state` - The state $x_k$ at the start of the period.
/// * `input` - The input $u_k$, held over the period.
/// * `time_step` - The control period $\Delta t$, in seconds.
/// * `substeps` - The number of RK4 steps $n$, at least 1.
///
/// # Returns
///
/// The state $x_{k+1}$ at the end of the period.
///
/// # Examples
///
/// ```
/// use regulate::plants::DoubleIntegrator;
/// use regulate_examples::hold;
///
/// let state: [f64; 2] = hold(&DoubleIntegrator, &[0.0, 0.0], &2.0, 1.0, 4);
/// assert!((state[0] - 1.0).abs() < 1e-12);
/// ```
pub fn hold<T: Real + From<u16>, P: Plant<T>>(
    plant: &P,
    state: &P::State,
    input: &P::Input,
    time_step: T,
    substeps: u16,
) -> P::State {
    let substep = time_step / T::from(substeps);
    (0..substeps).fold(*state, |state, _| rk4_step(plant, &state, input, substep))
}
