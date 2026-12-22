//! A cart-pole under pole placement, LQR and LQI, on a track that tilts.
//!
//! All three controllers are designed on the same linear model and run on the nonlinear plant
//! ([`CartPole`]). The cart moves half a metre, and at 6 s the track tilts by 2°, which none of
//! them knows. Then each is dropped from larger and larger angles to find where it stops
//! recovering.
//!
//! Run it with `cargo run -p regulate-examples --example cart_pole`.

use std::error::Error;

use nalgebra::{Complex, Matrix1, Matrix4, Vector1, Vector4};
use regulate::linear::{DiscreteStateSpace, Lqi, StateFeedback, ackermann_gain, lqr_gain};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::cart_pole::CartPole;
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};
use regulate_examples::hold;

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 0.01;
/// Control periods simulated: 14 s.
const STEPS: u32 = 1_400;
/// The most force the cart's motor gives, in N.
const FORCE_LIMIT: f64 = 20.0;
/// Where the cart is sent, in metres.
const TARGET: f64 = 0.5;
/// When the track tilts, in seconds.
const TILT_TIME: f64 = 6.0;

/// The states and forces of one run.
type Trace = Vec<(f64, [f64; 4], f64)>;

/// A balancing controller, from a position setpoint and the state to a force.
#[derive(Debug, Clone)]
enum Balancer {
    /// Static state feedback toward an upright pole over the setpoint.
    Static(StateFeedback<f64, 4, 1>),
    /// LQI on the cart's position.
    Integral(Lqi<f64, 4, 1, 1>),
}

impl Balancer {
    /// Returns the force for one control period.
    fn update(&mut self, position: f64, state: &Vector4<f64>) -> Result<f64, ControlError> {
        let command = match self {
            Self::Static(controller) => controller.update(&Vector4::new(position, 0.0, 0.0, 0.0), state, TIME_STEP)?,
            Self::Integral(controller) => controller.update(&Vector1::new(position), state, TIME_STEP)?,
        };
        Ok(command.x)
    }
}

/// The closed-loop poles to place, in 1/s: a slow pair for the cart and a fast one for the pole.
const CONTINUOUS_POLES: [Complex<f64>; 4] = [
    Complex::new(-2.0, 1.0),
    Complex::new(-2.0, -1.0),
    Complex::new(-5.0, 2.0),
    Complex::new(-5.0, -2.0),
];

/// Designs the three controllers, by name.
fn designs(plant: &DiscreteStateSpace<f64, 4, 1, 1>) -> Result<[(&'static str, Balancer); 3], ControlError> {
    let limits = [OutputLimits::symmetric(FORCE_LIMIT)?];
    // --8<-- [start:placement]
    // Discrete poles, z = e^(s Δt).
    let poles = CONTINUOUS_POLES.map(|pole| Complex::new(pole.re * TIME_STEP, pole.im * TIME_STEP).exp());
    let placed = ackermann_gain(plant.a(), plant.b(), &poles)?;
    // --8<-- [end:placement]
    // --8<-- [start:lqr]
    // Bryson's rule: 0.2 m, 1 m/s, 0.1 rad, 1 rad/s and 10 N are the largest acceptable values.
    let state_cost = Matrix4::from_diagonal(&Vector4::new(25.0, 1.0, 100.0, 1.0));
    let input_cost = Matrix1::new(0.01);
    let optimal = lqr_gain(plant.a(), plant.b(), &state_cost, &input_cost)?;
    // --8<-- [end:lqr]
    // --8<-- [start:lqi]
    let integral_cost = Matrix1::new(0.02);
    let integral = Lqi::new(plant, &state_cost, &integral_cost, &input_cost, limits)?;
    // --8<-- [end:lqi]
    for (name, gain) in [("placement", &placed), ("LQR", &optimal)] {
        println!("{name:<10} K = {:.2} {:.2} {:.2} {:.2}", gain.x, gain.y, gain.z, gain.w);
    }
    Ok([
        ("placement", Balancer::Static(StateFeedback::new(placed, limits)?)),
        ("LQR", Balancer::Static(StateFeedback::new(optimal, limits)?)),
        ("LQI", Balancer::Integral(integral)),
    ])
}

/// Moves the cart, then tilts the track under it.
fn move_and_tilt(mut controller: Balancer) -> Result<Trace, ControlError> {
    // --8<-- [start:run]
    let mut state = [0.0; 4];
    let mut trace = Trace::new();
    for step in 0..=STEPS {
        let time = f64::from(step) * TIME_STEP;
        let force = controller.update(TARGET, &Vector4::from(state))?;
        trace.push((time, state, force));
        let slope = if time < TILT_TIME { 0.0 } else { 2.0_f64.to_radians() };
        let plant = CartPole {
            slope,
            ..CartPole::ON_THE_LEVEL
        };
        state = hold(&plant, &state, &force, TIME_STEP, 10);
    }
    // --8<-- [end:run]
    Ok(trace)
}

/// Whether the pole comes back upright from rest at an angle, in degrees.
fn recovers(mut controller: Balancer, angle: f64) -> Result<bool, ControlError> {
    let mut state = [0.0, 0.0, angle.to_radians(), 0.0];
    for _ in 0..1_000 {
        let force = controller.update(0.0, &Vector4::from(state))?;
        state = hold(&CartPole::ON_THE_LEVEL, &state, &force, TIME_STEP, 10);
        let [_, _, tilt, _] = state;
        if tilt.abs() > std::f64::consts::FRAC_PI_2 {
            return Ok(false); // The pole is on the track.
        }
    }
    let [_, _, tilt, _] = state;
    Ok(tilt.abs() < 0.05)
}

/// Draws the position, angle and force of the three runs.
fn save_figure(options: Options, traces: &[(&'static str, Trace)]) -> std::io::Result<()> {
    let mut position =
        Figure::new("time (s)", "position (m)").line("setpoint", Color::Black, [(0.0, TARGET), (14.0, TARGET)]);
    let colors = [Color::Green, Color::Orange, Color::Blue];
    for ((name, trace), color) in traces.iter().zip(colors) {
        position = position.line(name, color, trace.iter().map(|&(time, [value, ..], _)| (time, value)));
    }
    let mut angle = position.legend(Corner::LowerRight).panel("pole angle (deg)");
    for ((_, trace), color) in traces.iter().zip(colors) {
        angle = angle.line(
            "",
            color,
            trace
                .iter()
                .map(|&(time, [_, _, tilt, _], _)| (time, tilt.to_degrees())),
        );
    }
    let mut force = angle.panel("force (N)");
    for ((_, trace), color) in traces.iter().zip(colors) {
        force = force.line("", color, trace.iter().map(|&(time, _, push)| (time, push)));
    }
    options.save("cart_pole", &force)?;
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let plant = CartPole::ON_THE_LEVEL.linearized()?.discretize(TIME_STEP)?;
    let designs = designs(&plant)?;
    let mut traces = Vec::new();
    for (name, controller) in &designs {
        traces.push((*name, move_and_tilt(controller.clone())?));
    }

    println!();
    println!(
        "{:<10} {:>16} {:>14} {:>16} {:>18}",
        "", "largest angle", "peak force", "error on level", "error on slope"
    );
    let error_at = |trace: &Trace, end: f64| {
        trace
            .iter()
            .take_while(|(time, _, _)| *time < end)
            .last()
            .map_or(f64::NAN, |(_, [position, ..], _)| TARGET - position)
    };
    for (name, trace) in &traces {
        let level = trace.iter().take_while(|(time, _, _)| *time < TILT_TIME);
        let (angle, force) = level.fold((0.0_f64, 0.0_f64), |(angle, force), (_, [_, _, tilt, _], push)| {
            (angle.max(tilt.abs()), force.max(push.abs()))
        });
        println!(
            "{name:<10} {:>12.1} deg {force:>12.2} N {:>14.4} m {:>16.4} m",
            angle.to_degrees(),
            error_at(trace, TILT_TIME),
            error_at(trace, 14.0),
        );
    }

    println!();
    for (name, controller) in &designs {
        let mut largest = 0.0;
        while largest < 90.0 && recovers(controller.clone(), largest + 1.0)? {
            largest += 1.0;
        }
        println!("{name:<10} recovers from {largest} deg");
    }

    save_figure(options, &traces)?;
    for (name, trace) in &traces {
        check(
            error_at(trace, TILT_TIME).abs() < 0.01,
            "every design should reach the setpoint on the level",
        )?;
        let on_slope = error_at(trace, 14.0).abs();
        if *name == "LQI" {
            check(on_slope < 0.01, "LQI should return to the setpoint on the slope")?;
        } else {
            check(on_slope > 0.02, "state feedback should be pushed off by the slope")?;
        }
    }
    Ok(())
}
