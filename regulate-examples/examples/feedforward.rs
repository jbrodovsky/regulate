//! Feedforward on a first-order lag: tracking a ramp with and without it.
//!
//! The setpoint ramps up for two seconds and then holds. A PI loop alone lags behind the ramp. With
//! model-based feedforward the model supplies the command and feedback only corrects what the model
//! misses, so tracking improves even when the model's time constant is 30% wrong.
//!
//! Run it with `cargo run -p regulate-examples --example feedforward`.

use std::error::Error;

use regulate::loops::Feedforward;
use regulate::pid::{Gains, Pid};
use regulate::plants::{FirstOrderLag, Plant};
use regulate::{ControlError, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 1e-3;
/// Control periods simulated: 4 s.
const STEPS: u32 = 4_000;
/// The plant's DC gain $K$.
const GAIN: f64 = 2.0;
/// The plant's time constant $\tau$, in seconds.
const TIME_CONSTANT: f64 = 0.5;
/// The ramp's slope, in units per second.
const RAMP_RATE: f64 = 2.0;
/// When the ramp ends, in seconds.
const RAMP_END: f64 = 2.0;

/// The setpoint $r$ and its rate $\dot{r}$: a ramp, then a hold.
fn reference(time: f64) -> (f64, f64) {
    if time < RAMP_END {
        (RAMP_RATE * time, RAMP_RATE)
    } else {
        (RAMP_RATE * RAMP_END, 0.0)
    }
}

// --8<-- [start:track]
/// Tracks the reference with a PI loop and the given feedforward.
fn track(plant: &FirstOrderLag<f64>, feedforward: &Feedforward<f64>) -> Result<Response, ControlError> {
    let mut controller = Pid::new(Gains::parallel(1.0, 2.0, 0.0)?, OutputLimits::symmetric(5.0)?);
    simulate(plant, [0.0], TIME_STEP, STEPS, |time, state| {
        let (setpoint, setpoint_rate) = reference(time);
        let model_command = feedforward.command(setpoint, setpoint_rate)?;
        // Added before saturation, so the limits and the anti-windup act on the total.
        controller.update_with_feedforward(setpoint, plant.output(&state), model_command, TIME_STEP)
    })
}
// --8<-- [end:track]

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let plant = FirstOrderLag::new(GAIN, TIME_CONSTANT)?;

    // --8<-- [start:design]
    // The inverse of K / (τ s + 1): u = r / K + (τ / K) dr/dt.
    let none = Feedforward::new(0.0, 0.0)?;
    let exact = Feedforward::new(1.0 / GAIN, TIME_CONSTANT / GAIN)?;
    let wrong = Feedforward::new(1.0 / GAIN, 1.3 * TIME_CONSTANT / GAIN)?;
    // --8<-- [end:design]
    let without = track(&plant, &none)?;
    let with = track(&plant, &exact)?;
    let with_wrong_model = track(&plant, &wrong)?;

    let worst = |response: &Response| response.worst_error(0.0, |time| reference(time).0);
    println!("worst tracking error on the ramp and after it");
    println!("PI alone:                         {:.4}", worst(&without));
    println!("with feedforward, tau 30% wrong:  {:.4}", worst(&with_wrong_model));
    println!("with feedforward, exact model:    {:.4}", worst(&with));

    let error = |response: &Response| -> Vec<(f64, f64)> {
        response
            .output_points()
            .map(|(time, output)| (time, reference(time).0 - output))
            .collect()
    };
    options.save(
        "feedforward",
        &Figure::new("time (s)", "output")
            .line(
                "setpoint",
                Color::Black,
                without.times.iter().map(|&time| (time, reference(time).0)),
            )
            .line("PI alone", Color::Orange, without.output_points())
            .line("PI + feedforward", Color::Blue, with.output_points())
            .legend(Corner::LowerRight)
            .panel("tracking error")
            .line("PI alone", Color::Orange, error(&without))
            .line("feedforward, 30% wrong", Color::Green, error(&with_wrong_model))
            .line("feedforward, exact", Color::Blue, error(&with))
            .legend(Corner::UpperRight),
    )?;

    check(worst(&with) < 0.01, "an exact model should track the ramp to 1%")?;
    check(
        worst(&with_wrong_model) < 0.4 * worst(&without),
        "a 30% wrong model should still remove more than half of the error",
    )
}
