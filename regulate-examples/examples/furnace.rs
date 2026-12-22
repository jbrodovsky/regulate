//! A furnace firing: a slow, nonlinear plant whose heater can only heat.
//!
//! The kiln ramps to 900 °C, soaks, drops to 600 °C and soaks again. A PI loop designed for the
//! cold furnace is compared with the same loop given a feedforward of the heat balance and an
//! integral gain scheduled on temperature. The feedforward's model has 15% too little radiation.
//!
//! Run it with `cargo run -p regulate-examples --example furnace`.

use std::error::Error;

use regulate::loops::Schedule;
use regulate::pid::{Gains, Pid};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::furnace::Furnace;
use regulate_examples::harness::{Options, Response, check, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 1.0;
/// Control periods simulated: 5 h.
const STEPS: u32 = 18_000;
/// The heater's power, in W.
const HEATER_POWER: f64 = 6_000.0;
/// The closed-loop time constant $\tau_{cl}$ to design for, in seconds.
const CLOSED_LOOP_TIME_CONSTANT: f64 = 60.0;

/// The firing schedule: time in seconds and temperature in °C, joined by straight lines.
const FIRING: [(f64, f64); 6] = [
    (0.0, 20.0),
    (5_400.0, 900.0),
    (9_000.0, 900.0),
    (10_200.0, 600.0),
    (14_400.0, 600.0),
    (18_000.0, 600.0),
];

// --8<-- [start:reference]
/// The temperature setpoint $r$, in °C, and its rate $\dot{r}$, in K/s.
fn firing(time: f64) -> (f64, f64) {
    let segments = FIRING.iter().zip(FIRING.iter().skip(1));
    for (&(start, from), &(end, to)) in segments {
        if time < end {
            let rate = (to - from) / (end - start);
            return (from + rate * (time - start), rate);
        }
    }
    (600.0, 0.0)
}
// --8<-- [end:reference]

// --8<-- [start:design]
/// PI gains for the furnace linearized at one temperature.
///
/// The plant is a lag with gain $1 / q'(T)$ and time constant $C / q'(T)$, and cancelling its pole
/// gives $k_p = C / \tau_{cl}$ and $k_i = q'(T) / \tau_{cl}$.
fn design(temperature: f64) -> Result<Gains<f64>, ControlError> {
    Gains::parallel(
        Furnace::KILN.heat_capacity / CLOSED_LOOP_TIME_CONSTANT,
        Furnace::KILN.loss_slope(temperature) / CLOSED_LOOP_TIME_CONSTANT,
        0.0,
    )
}
// --8<-- [end:design]

/// The kiln with its PI loop designed cold and nothing else.
fn fire_with_fixed_gains() -> Result<Response, ControlError> {
    let mut controller = Pid::new(design(20.0)?, OutputLimits::new(0.0, HEATER_POWER)?);
    simulate(&Furnace::KILN, [20.0; 2], TIME_STEP, STEPS, |time, [_, measured]| {
        controller.update(&firing(time).0, &measured, TIME_STEP)
    })
}

/// The kiln with the heat balance as feedforward and gains scheduled on temperature.
fn fire_with_model() -> Result<Response, ControlError> {
    // --8<-- [start:control]
    let model = Furnace {
        radiating_area: 0.85 * Furnace::KILN.radiating_area,
        ..Furnace::KILN
    };
    let schedule = Schedule::new(
        [20.0, 300.0, 600.0, 900.0],
        [design(20.0)?, design(300.0)?, design(600.0)?, design(900.0)?],
    )?;
    // The heater heats and cannot cool, so the limits are one-sided.
    let limits = OutputLimits::new(0.0, HEATER_POWER)?;
    let mut controller = Pid::new(schedule.evaluate(20.0)?, limits);
    simulate(&Furnace::KILN, [20.0; 2], TIME_STEP, STEPS, |time, [_, measured]| {
        let (setpoint, setpoint_rate) = firing(time);
        // P = C dr/dt + q(r): the power that would follow the setpoint exactly.
        let model_power = model.heat_capacity * setpoint_rate + model.heat_loss(setpoint);
        controller.set_gains(schedule.evaluate(measured)?);
        controller.update_with_feedforward(setpoint, measured, model_power, TIME_STEP)
    })
    // --8<-- [end:control]
}

/// The largest error between two times, in K.
fn worst_between(response: &Response, start: f64, end: f64) -> f64 {
    response
        .output_points()
        .filter(|&(time, _)| time >= start && time < end)
        .map(|(time, output)| (firing(time).0 - output).abs())
        .fold(0.0, f64::max)
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let kiln = Furnace::KILN;
    println!("{:>8} {:>12} {:>16} {:>10}", "T", "loss", "time constant", "k_i");
    for temperature in [20.0, 300.0, 600.0, 900.0] {
        println!(
            "{temperature:>6} C {:>10.0} W {:>14.0} s {:>10.4}",
            kiln.heat_loss(temperature),
            kiln.heat_capacity / kiln.loss_slope(temperature),
            design(temperature)?.integral(),
        );
    }
    let fixed = fire_with_fixed_gains()?;
    let modelled = fire_with_model()?;

    println!();
    println!(
        "{:<24} {:>12} {:>24}",
        "worst error", "cold PI", "feedforward + schedule"
    );
    for (label, start, end) in [
        ("heating", 0.0, 5_400.0),
        ("soak at 900 C", 5_400.0, 9_000.0),
        ("cooling", 9_000.0, 10_200.0),
        ("soak at 600 C", 10_200.0, 18_000.0),
    ] {
        println!(
            "{label:<24} {:>10.1} K {:>22.1} K",
            worst_between(&fixed, start, end),
            worst_between(&modelled, start, end)
        );
    }

    let hours = |points: Vec<(f64, f64)>| {
        points
            .into_iter()
            .step_by(20)
            .map(|(time, value)| (time / 3_600.0, value))
    };
    let error = |response: &Response| {
        response
            .output_points()
            .map(|(time, output)| (time, firing(time).0 - output))
            .collect::<Vec<_>>()
    };
    let kilowatts = |response: &Response| {
        response
            .command_points()
            .map(|(time, power)| (time, 1e-3 * power))
            .collect::<Vec<_>>()
    };
    options.save(
        "furnace",
        &Figure::new("time (h)", "temperature (°C)")
            .line(
                "setpoint",
                Color::Black,
                FIRING.iter().map(|&(time, value)| (time / 3_600.0, value)),
            )
            .line("cold PI", Color::Orange, hours(fixed.output_points().collect()))
            .line(
                "feedforward + schedule",
                Color::Blue,
                hours(modelled.output_points().collect()),
            )
            .legend(Corner::LowerRight)
            .panel("error (K)")
            .line("", Color::Orange, hours(error(&fixed)))
            .line("", Color::Blue, hours(error(&modelled)))
            .panel("heater power (kW)")
            .line("", Color::Orange, hours(kilowatts(&fixed)))
            .line("", Color::Blue, hours(kilowatts(&modelled)))
            .limit("limit", 1e-3 * HEATER_POWER)
            .y_range(0.0..8.0)
            .legend(Corner::UpperRight),
    )?;

    check(
        worst_between(&modelled, 0.0, 9_000.0) < 0.5 * worst_between(&fixed, 0.0, 9_000.0),
        "the model should at least halve the error while heating",
    )?;
    check(
        worst_between(&modelled, 14_400.0, 18_000.0) < 0.5,
        "the second soak should hold",
    )
}
