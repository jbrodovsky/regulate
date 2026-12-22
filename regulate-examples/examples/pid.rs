//! PID control of a mass on a spring: what each term does, and where the actuator limit belongs.
//!
//! The plant is a [`MassSpringDamper`] that takes 4 N to hold at 1 m. Three controllers step it
//! there: proportional only, which settles short; with integral action, which removes the error; and
//! with derivative action, which adds the damping that allows more gain. Then the full PID is run
//! against a tight force limit, once with the limit inside the controller and once with it outside.
//!
//! Run it with `cargo run -p regulate-examples --example pid`.

use std::error::Error;

use regulate::pid::{Gains, Pid};
use regulate::plants::{MassSpringDamper, Plant};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, print_metrics, print_metrics_header, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 1e-3;
/// Control periods simulated: 10 s.
const STEPS: u32 = 10_000;
/// The position setpoint, in metres.
const SETPOINT: f64 = 1.0;
/// The force limit of the first three runs, in N: high enough not to matter.
const WIDE_LIMIT: f64 = 100.0;
/// The force limit of the windup runs, in N. Holding the setpoint takes 4 N.
const TIGHT_LIMIT: f64 = 6.0;

// --8<-- [start:step]
/// Steps the mass to the setpoint, with the force clamped to `actuator` on its way to the plant.
fn step_response(
    mut controller: Pid<f64>,
    plant: &MassSpringDamper<f64>,
    actuator: OutputLimits<f64>,
) -> Result<Response, ControlError> {
    simulate(plant, [0.0, 0.0], TIME_STEP, STEPS, |_, state| {
        let force = controller.update(&SETPOINT, &plant.output(&state), TIME_STEP)?;
        Ok(actuator.clamp(force))
    })
}
// --8<-- [end:step]

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let plant = MassSpringDamper::new(1.0, 2.0, 4.0)?;
    let wide = OutputLimits::symmetric(WIDE_LIMIT)?;

    // --8<-- [start:controllers]
    let proportional = Pid::new(Gains::parallel(8.0, 0.0, 0.0)?, wide);
    let with_integral = Pid::new(Gains::parallel(8.0, 8.0, 0.0)?, wide);
    // The derivative acts on the measurement, through a 10 ms low-pass filter.
    let with_derivative = Pid::builder(Gains::parallel(20.0, 25.0, 7.0)?, wide)
        .derivative_filter(0.01)
        .build()?;
    // --8<-- [end:controllers]
    let p = step_response(proportional, &plant, wide)?;
    let pi = step_response(with_integral, &plant, wide)?;
    let pid = step_response(with_derivative, &plant, wide)?;

    // --8<-- [start:windup]
    let tight = OutputLimits::symmetric(TIGHT_LIMIT)?;
    let limit_inside = Pid::builder(with_derivative.gains(), tight)
        .derivative_filter(0.01)
        .build()?;
    let limit_outside = with_derivative; // still believes it can command 100 N
    let inside = step_response(limit_inside, &plant, tight)?;
    let outside = step_response(limit_outside, &plant, tight)?;
    // --8<-- [end:windup]

    print_metrics_header();
    let rows = [
        ("P", &p),
        ("PI", &pi),
        ("PID", &pid),
        ("PID, 6 N inside", &inside),
        ("PID, 6 N outside", &outside),
    ];
    for (label, response) in rows {
        print_metrics(label, &response.metrics(SETPOINT)?);
    }

    options.save(
        "pid",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, SETPOINT), (10.0, SETPOINT)])
            .line("P", Color::Orange, p.output_points())
            .line("PI", Color::Green, pi.output_points())
            .line("PID", Color::Blue, pid.output_points())
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Orange, p.command_points())
            .line("", Color::Green, pi.command_points())
            .line("", Color::Blue, pid.command_points()),
    )?;
    options.save(
        "pid_windup",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, SETPOINT), (10.0, SETPOINT)])
            .line("limit outside the controller", Color::Orange, outside.output_points())
            .line("limit inside the controller", Color::Blue, inside.output_points())
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Orange, outside.command_points())
            .line("", Color::Blue, inside.command_points())
            .limit("limit", TIGHT_LIMIT)
            .legend(Corner::LowerRight),
    )?;

    // Without integral action the error is k / (k + k_p) = 4 / 12 of the setpoint.
    check(
        (p.metrics(SETPOINT)?.steady_state_error - 1.0 / 3.0).abs() < 1e-2,
        "P should settle a third short",
    )?;
    check(
        pi.metrics(SETPOINT)?.steady_state_error.abs() < 1e-2,
        "integral action should remove the error",
    )?;
    check(
        pid.metrics(SETPOINT)?.settling_time < pi.metrics(SETPOINT)?.settling_time,
        "derivative action should settle sooner",
    )?;
    check(
        inside.metrics(SETPOINT)?.overshoot < 0.5 * outside.metrics(SETPOINT)?.overshoot,
        "the limit inside the controller should halve the overshoot at least",
    )
}
