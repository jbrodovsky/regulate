//! The snippets shown on the user guide's "Concepts" pages, compiled and tested.
//!
//! The regions between `--8<--` markers are the snippets. Those that can fail sit in functions that
//! return `Result`, and the tests check what they return.

#![cfg(any(feature = "std", feature = "libm"))]

use regulate::linear::ContinuousStateSpace;
use regulate::metrics::{StepConfig, StepMetrics, step_metrics};
use regulate::pid::{Gains, Pid};
use regulate::plants::{FirstOrderLag, Plant, rk4_step};
use regulate::{ControlError, Controller, OutputLimits};

use nalgebra::{Matrix1, Matrix2, Vector1, Vector2};

// --8<-- [start:own_controller]
/// Relay control, as in a thermostat: full power below the setpoint, none above it, and no change
/// inside the deadband.
struct Relay {
    power: f64,
    deadband: f64,
    on: bool,
}

impl Controller for Relay {
    type Scalar = f64;
    type Setpoint = f64;
    type Measurement = f64;
    type Output = f64;

    fn update(&mut self, setpoint: &f64, measurement: &f64, _time_step: f64) -> Result<f64, ControlError> {
        let error = setpoint - measurement;
        if !error.is_finite() {
            return Err(ControlError::NonFinite); // before touching the state
        }
        if error.abs() > self.deadband {
            self.on = error > 0.0;
        }
        Ok(if self.on { self.power } else { 0.0 })
    }

    fn reset(&mut self) {
        self.on = false;
    }
}
// --8<-- [end:own_controller]

// --8<-- [start:generic_loop]
/// Closes a loop around any plant, with any controller of one output and one command.
fn close_loop<C, P>(controller: &mut C, plant: &P, setpoint: f64, time_step: f64) -> Result<f64, ControlError>
where
    C: Controller<Scalar = f64, Setpoint = f64, Measurement = f64, Output = f64>,
    P: Plant<f64, Input = f64, Output = f64>,
    P::State: Default,
{
    let mut state = P::State::default();
    for _ in 0..5_000 {
        let command = controller.update(&setpoint, &plant.output(&state), time_step)?;
        state = rk4_step(plant, &state, &command, time_step);
    }
    Ok(plant.output(&state))
}
// --8<-- [end:generic_loop]

fn swap() -> Result<(f64, f64), ControlError> {
    // --8<-- [start:swap]
    let oven = FirstOrderLag::new(2.0, 0.5)?;
    let mut pid = Pid::new(Gains::parallel(1.0, 4.0, 0.0)?, OutputLimits::new(0.0, 10.0)?);
    let mut relay = Relay {
        power: 10.0,
        deadband: 0.1,
        on: false,
    };
    let with_pid = close_loop(&mut pid, &oven, 5.0, 1e-3)?; // settles on 5.0
    let with_relay = close_loop(&mut relay, &oven, 5.0, 1e-3)?; // cycles within 0.2 of it
    // --8<-- [end:swap]
    Ok((with_pid, with_relay))
}

#[test]
fn one_loop_runs_any_controller() {
    let (with_pid, with_relay) = swap().unwrap();
    assert!((with_pid - 5.0).abs() < 1e-3);
    assert!((with_relay - 5.0).abs() < 0.2);
}

type Unchanged = (Pid<f64>, Pid<f64>, Result<f64, ControlError>);

fn unchanged() -> Result<Unchanged, ControlError> {
    // --8<-- [start:unchanged]
    let mut controller = Pid::new(Gains::parallel(1.0, 2.0, 0.0)?, OutputLimits::symmetric(5.0)?);
    controller.update(&1.0, &0.5, 0.01)?;
    let before = controller;
    let result = controller.update(&1.0, &f64::NAN, 0.01);
    // result == Err(ControlError::NonFinite), and controller == before
    // --8<-- [end:unchanged]
    Ok((controller, before, result))
}

#[test]
fn an_error_leaves_the_state_alone() {
    let (controller, before, result) = unchanged().unwrap();
    assert_eq!(result, Err(ControlError::NonFinite));
    assert_eq!(controller, before);
}

fn metrics() -> Result<StepMetrics<f64>, ControlError> {
    // --8<-- [start:metrics]
    let plant = FirstOrderLag::new(1.0, 0.5)?;
    let mut controller = Pid::new(Gains::parallel(2.0, 4.0, 0.0)?, OutputLimits::symmetric(10.0)?);
    let (mut times, mut outputs) = (Vec::new(), Vec::new());
    let mut state = [0.0];
    for step in 0..4_000 {
        let output = plant.output(&state);
        times.push(f64::from(step) * 1e-3);
        outputs.push(output);
        let command = controller.update(&1.0, &output, 1e-3)?;
        state = rk4_step(&plant, &state, &command, 1e-3);
    }
    let metrics = step_metrics(&times, &outputs, 1.0, &StepConfig::default())?;
    // k_p = 2 and k_i = k_p / τ cancel the lag, which leaves a time constant of 0.25 s:
    // metrics.rise_time is 0.25 ln 9 = 0.55 s, and metrics.overshoot is zero.
    // --8<-- [end:metrics]
    Ok(metrics)
}

#[test]
fn a_response_is_measured() {
    let metrics = metrics().unwrap();
    assert!((metrics.rise_time - 0.25 * 9.0_f64.ln()).abs() < 2e-3);
    assert!(metrics.overshoot < 1e-3);
}

fn discretize() -> Result<Vector2<f64>, ControlError> {
    // --8<-- [start:discretize]
    // A mass on a spring with a damper: m = 1 kg, c = 0.5 N·s/m, k = 4 N/m. x = [position, velocity].
    let model = ContinuousStateSpace::new(
        Matrix2::new(0.0, 1.0, -4.0, -0.5), // A
        Vector2::new(0.0, 1.0),             // B
        Vector2::new(1.0, 0.0).transpose(), // C: the position is measured
        Matrix1::new(0.0),                  // D
    )?;
    let plant = model.discretize(0.01)?; // A_d = plant.a(), B_d = plant.b()
    // Released from 1 m, it heads back to rest.
    let state = plant.next_state(&Vector2::new(1.0, 0.0), &Vector1::new(0.0))?;
    // --8<-- [end:discretize]
    Ok(state)
}

#[test]
fn a_model_is_discretized() {
    let state = discretize().unwrap();
    assert!(state.x < 1.0 && state.y < 0.0);
}
