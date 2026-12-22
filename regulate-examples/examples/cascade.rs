//! A cascade: a position loop drives a speed loop, which drives a force.
//!
//! The plant is a 1 kg cart ([`DoubleIntegrator`]) whose actuator gives at most 1 N, so a 5 m move
//! saturates it. The speed loop sees that limit. The position loop does not, and without help its
//! integrator winds up. [`Cascade`] passes the speed loop's saturation outward each step.
//!
//! Run it with `cargo run -p regulate-examples --example cascade`.

use std::error::Error;

use regulate::loops::Cascade;
use regulate::pid::{Gains, Pid};
use regulate::plants::DoubleIntegrator;
use regulate::{Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check, print_metrics, print_metrics_header, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 5e-3;
/// Control periods simulated: 40 s.
const STEPS: u32 = 8_000;
/// The move, in metres.
const TARGET: f64 = 5.0;
/// The actuator's limit, in N.
const FORCE_LIMIT: f64 = 1.0;

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    // --8<-- [start:cascade]
    // Inner: speed to force, limited to what the actuator can do. Outer: position to speed.
    let speed_loop = Pid::new(Gains::parallel(8.0, 8.0, 0.0)?, OutputLimits::symmetric(FORCE_LIMIT)?);
    let position_loop = Pid::new(Gains::parallel(1.0, 0.2, 0.0)?, OutputLimits::symmetric(20.0)?);

    let mut cascade = Cascade::new(position_loop, speed_loop);
    let with_feedback = simulate(&DoubleIntegrator, [0.0; 2], TIME_STEP, STEPS, |_, state| {
        // The measurement is the pair (position, speed), which is this plant's state.
        cascade.update(&TARGET, &state.into(), TIME_STEP)
    })?;
    // --8<-- [end:cascade]

    // --8<-- [start:by_hand]
    // The same loops, called by hand. The position loop never hears that the force is saturated.
    let (mut outer, mut inner) = (position_loop, speed_loop);
    let without = simulate(&DoubleIntegrator, [0.0; 2], TIME_STEP, STEPS, |_, [position, speed]| {
        let speed_setpoint = outer.update(&TARGET, &position, TIME_STEP)?;
        inner.update(&speed_setpoint, &speed, TIME_STEP)
    })?;
    // --8<-- [end:by_hand]

    print_metrics_header();
    print_metrics("cascade", &with_feedback.metrics(TARGET)?);
    print_metrics("by hand, no saturation feedback", &without.metrics(TARGET)?);

    options.save(
        "cascade",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, TARGET), (40.0, TARGET)])
            .line("no saturation feedback", Color::Orange, without.output_points())
            .line("cascade", Color::Blue, with_feedback.output_points())
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Orange, without.command_points())
            .line("", Color::Blue, with_feedback.command_points())
            .limit("limit", FORCE_LIMIT)
            .limit("", -FORCE_LIMIT)
            .legend(Corner::LowerRight),
    )?;

    check(
        with_feedback.metrics(TARGET)?.overshoot < 0.7 * without.metrics(TARGET)?.overshoot,
        "saturation feedback should cut the overshoot by a third at least",
    )
}
