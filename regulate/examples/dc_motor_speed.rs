//! A PI speed loop on a DC motor: step-response metrics, anti-windup and bumpless transfer.
//!
//! The plant is [`DcMotor`] with a small hobby motor's parameters, fed from a 12 V supply. The
//! controller runs at 1 kHz; between its updates the motor is integrated with [`rk4_step`] in ten
//! sub-steps, since its electrical time constant (0.5 ms) is shorter than the control period. The
//! PI gains cancel the motor's mechanical pole, so the designed closed loop is a first-order lag. The example runs four
//! scenarios and exits with an error if a result leaves the bounds it states:
//!
//! 1. A 50 rad/s step, small enough that the supply never saturates. Its rise and settling
//!    times match the first-order design.
//! 2. A 300 rad/s step with the supply limit inside the controller, where anti-windup sees it.
//! 3. The same step with the limit applied outside the controller, as a wrapper, so the
//!    integrator winds up while the supply saturates and the speed overshoots.
//! 4. A switch from manual to automatic. With [`Pid::track`] the command carries on from the
//!    operator's; without it, it jumps.
//!
//! Run it with `cargo run -p regulate --example dc_motor_speed`.

use std::error::Error;

use regulate::metrics::{StepConfig, StepMetrics, step_metrics};
use regulate::pid::{Gains, Pid};
use regulate::plants::{DcMotor, Plant, rk4_step};
use regulate::{ControlError, Controller, OutputLimits};

/// The controller's period $\Delta t$, in seconds: a 1 kHz loop.
const TIME_STEP: f64 = 1e-3;
/// RK4 sub-steps of the motor per control period, with the voltage held across them.
const PLANT_SUBSTEPS: u32 = 10;
/// Control periods simulated per step response: 1 s, long enough for the last sample to be the
/// final value.
const STEPS: u32 = 1_000;
/// One trace row every this many periods.
const ROW_EVERY: u32 = 50;
/// The supply voltage, in volts: the drive can apply $\pm 12$ V and no more.
const SUPPLY_VOLTAGE: f64 = 12.0;
/// The small speed step, in rad/s: its first command, $k_p r = 5$ V, is inside the supply.
const SMALL_STEP: f64 = 50.0;
/// The large speed step, in rad/s (about 2900 rpm): it saturates the supply for about 35 ms.
const LARGE_STEP: f64 = 300.0;
/// The closed-loop time constant the PI gains are designed for, in seconds.
const CLOSED_LOOP_TIME_CONSTANT: f64 = 0.02;

/// Rotor inertia $J$, in kg·m².
const INERTIA: f64 = 2e-5;
/// Viscous friction $b$, in N·m·s.
const FRICTION: f64 = 1e-5;
/// Torque and back-EMF constant $K_t$, in N·m/A.
const MOTOR_CONSTANT: f64 = 0.02;
/// Armature resistance $R$, in ohms.
const RESISTANCE: f64 = 2.0;
/// Armature inductance $L$, in henries.
const INDUCTANCE: f64 = 1e-3;

/// The sampled closed-loop response of one run.
#[derive(Debug, Default)]
struct Response {
    /// Sample times $t_k$, in seconds.
    times: Vec<f64>,
    /// Measured speeds $\omega_k$, in rad/s.
    speeds: Vec<f64>,
    /// Voltages actually applied to the motor, in volts.
    voltages: Vec<f64>,
}

/// Designs PI gains that cancel the motor's mechanical pole.
///
/// Neglecting the armature inductance (its time constant $L / R$ is 0.5 ms), the motor is a first-order lag from voltage to speed
/// with DC gain $K$ and mechanical time constant $\tau_m$. Placing the PI zero on its pole
/// leaves a first-order closed loop with time constant $\tau_{cl}$:
///
/// ```math
/// \tau_m = \frac{J R}{R b + K_t^2}, \qquad
/// k_p = \frac{\tau_m}{K \tau_{cl}}, \qquad
/// k_i = \frac{k_p}{\tau_m}
/// ```
fn pi_gains(motor: &DcMotor<f64>) -> Result<Gains<f64>, ControlError> {
    let mechanical_time_constant = INERTIA * RESISTANCE / (RESISTANCE * FRICTION + MOTOR_CONSTANT * MOTOR_CONSTANT);
    let proportional_gain = mechanical_time_constant / (motor.dc_gain() * CLOSED_LOOP_TIME_CONSTANT);
    let integral_gain = proportional_gain / mechanical_time_constant;
    Gains::parallel(proportional_gain, integral_gain, 0.0)
}

// --8<-- [start:simulate]
/// Runs a setpoint step from rest and records the response.
///
/// Each period the controller reads the speed and commands a voltage, the drive clamps it to
/// the supply, and the motor integrates over the period with that voltage held:
///
/// ```math
/// u_k = \kappa(r, \omega_k), \qquad
/// V_k = \operatorname{clamp}(u_k, -V_s, V_s), \qquad
/// x_{k+1} = \operatorname{RK4}^{n}(x_k, V_k, \Delta t / n)
/// ```
fn step_response(controller: &mut Pid<f64>, motor: &DcMotor<f64>, setpoint: f64) -> Result<Response, ControlError> {
    let supply = OutputLimits::symmetric(SUPPLY_VOLTAGE)?;
    let mut state = [0.0, 0.0];
    let mut response = Response::default();
    for step in 0..=STEPS {
        let speed = motor.output(&state);
        let command = controller.update(&setpoint, &speed, TIME_STEP)?;
        let voltage = supply.clamp(command);
        response.times.push(f64::from(step) * TIME_STEP);
        response.speeds.push(speed);
        response.voltages.push(voltage);
        state = hold(motor, &state, voltage);
    }
    Ok(response)
}

/// Integrates the motor over one control period with the voltage held: $n$ RK4 sub-steps.
fn hold(motor: &DcMotor<f64>, state: &[f64; 2], voltage: f64) -> [f64; 2] {
    let substep = TIME_STEP / f64::from(PLANT_SUBSTEPS);
    (0..PLANT_SUBSTEPS).fold(*state, |state, _| rk4_step(motor, &state, voltage, substep))
}
// --8<-- [end:simulate]

/// The commands around a switch from manual to automatic.
#[derive(Debug, Clone, Copy)]
struct Transfer {
    /// The operator's last command, in volts.
    manual: f64,
    /// The controller's first command after the switch, in volts.
    automatic: f64,
}

// --8<-- [start:transfer]
/// Holds the motor at 3 V for 0.5 s, as an operator would, then hands it to the controller with
/// a 150 rad/s setpoint.
///
/// With `tracking`, the controller follows the operator through [`Pid::track`], which
/// back-solves its integrator so that the law would have produced the applied voltage.
fn manual_to_automatic(
    controller: &mut Pid<f64>,
    motor: &DcMotor<f64>,
    tracking: bool,
) -> Result<Transfer, ControlError> {
    let (manual, setpoint) = (3.0, 150.0);
    let mut state = [0.0, 0.0];
    for _ in 0..500 {
        if tracking {
            controller.track(setpoint, motor.output(&state), manual, TIME_STEP)?;
        }
        state = hold(motor, &state, manual);
    }
    let automatic = controller.update(&setpoint, &motor.output(&state), TIME_STEP)?;
    Ok(Transfer { manual, automatic })
}
// --8<-- [end:transfer]

/// Prints one row of the metrics table.
fn print_metrics(label: &str, metrics: &StepMetrics<f64>) {
    println!(
        "{label:<32} {:>8.1} ms {:>8.1} % {:>8.1} ms {:>9.3} rad/s",
        1e3 * metrics.rise_time,
        1e2 * metrics.overshoot,
        1e3 * metrics.settling_time,
        metrics.steady_state_error,
    );
}

/// Returns an error carrying `message` unless `condition` holds.
fn check(condition: bool, message: &str) -> Result<(), Box<dyn Error>> {
    if condition { Ok(()) } else { Err(message.into()) }
}

fn main() -> Result<(), Box<dyn Error>> {
    let motor = DcMotor::new(INERTIA, FRICTION, MOTOR_CONSTANT, RESISTANCE, INDUCTANCE)?;
    let gains = pi_gains(&motor)?;
    let supply = OutputLimits::symmetric(SUPPLY_VOLTAGE)?;
    let config = StepConfig::default();

    // A first-order lag with time constant τ rises from 10% to 90% in τ ln 9 and enters the 2%
    // band at τ ln 50.
    let design_rise_time = CLOSED_LOOP_TIME_CONSTANT * 9.0_f64.ln();
    let design_settling_time = CLOSED_LOOP_TIME_CONSTANT * 50.0_f64.ln();
    let small = step_response(&mut Pid::new(gains, supply), &motor, SMALL_STEP)?;
    let small_metrics = step_metrics(&small.times, &small.speeds, SMALL_STEP, &config)?;

    // --8<-- [start:controllers]
    // The supply limit inside the controller: saturation is part of the law, so the default
    // clamping anti-windup stops integrating while the supply is saturated.
    let mut limited = Pid::new(gains, supply);
    // The supply limit as a wrapper: the controller believes it can command 1 kV, so its
    // integrator keeps winding up while the drive clamps the command to 12 V.
    let mut wrapped = Pid::new(gains, OutputLimits::symmetric(1e3)?);
    // --8<-- [end:controllers]
    let inside = step_response(&mut limited, &motor, LARGE_STEP)?;
    let outside = step_response(&mut wrapped, &motor, LARGE_STEP)?;
    let inside_metrics = step_metrics(&inside.times, &inside.speeds, LARGE_STEP, &config)?;
    let outside_metrics = step_metrics(&outside.times, &outside.speeds, LARGE_STEP, &config)?;

    println!("DC motor speed loop: +/-{SUPPLY_VOLTAGE} V supply, 1 kHz");
    println!(
        "PI gains: k_p = {:.4} V/(rad/s), k_i = {:.4} V/rad, for a {:.0} ms closed loop",
        gains.proportional(),
        gains.integral(),
        1e3 * CLOSED_LOOP_TIME_CONSTANT,
    );
    println!();
    println!("{LARGE_STEP} rad/s step");
    println!("{:>8} {:>22} {:>22}", "", "limit in controller", "limit as wrapper");
    println!(
        "{:>8} {:>11} {:>10} {:>11} {:>10}",
        "time", "speed", "voltage", "speed", "voltage"
    );
    let samples = inside.times.iter().zip(&inside.speeds).zip(&inside.voltages);
    let wrapped_samples = outside.speeds.iter().zip(&outside.voltages);
    for (step, (((time, speed), voltage), (wrapped_speed, wrapped_voltage))) in
        (0_u32..).zip(samples.zip(wrapped_samples))
    {
        if step.is_multiple_of(ROW_EVERY) {
            println!(
                "{:>5.0} ms {speed:>11.2} {voltage:>10.3} {wrapped_speed:>11.2} {wrapped_voltage:>10.3}",
                1e3 * time
            );
        }
    }
    println!();
    println!(
        "{:<32} {:>11} {:>10} {:>11} {:>15}",
        "", "rise time", "overshoot", "settling", "ss error"
    );
    println!(
        "{:<32} {:>8.1} ms {:>8.1} % {:>8.1} ms",
        "design (first-order lag)",
        1e3 * design_rise_time,
        0.0,
        1e3 * design_settling_time
    );
    print_metrics(&format!("{SMALL_STEP} rad/s, unsaturated"), &small_metrics);
    print_metrics(&format!("{LARGE_STEP} rad/s, limit in controller"), &inside_metrics);
    print_metrics(&format!("{LARGE_STEP} rad/s, limit as wrapper"), &outside_metrics);

    let tracked = manual_to_automatic(&mut Pid::new(gains, supply), &motor, true)?;
    let untracked = manual_to_automatic(&mut Pid::new(gains, supply), &motor, false)?;
    println!();
    println!(
        "manual to automatic: operator {:.3} V, then {:.3} V with Pid::track, {:.3} V without",
        tracked.manual, tracked.automatic, untracked.automatic
    );

    check(
        (small_metrics.rise_time / design_rise_time - 1.0).abs() < 0.1
            && (small_metrics.settling_time / design_settling_time - 1.0).abs() < 0.1,
        "unsaturated, the rise and settling times should be within 10% of the first-order design",
    )?;
    check(
        small_metrics.overshoot < 0.01,
        "unsaturated, the overshoot should stay under 1%",
    )?;
    check(
        inside_metrics.overshoot < 0.01,
        "with the limit in the controller, the overshoot should stay under 1%",
    )?;
    check(
        outside_metrics.overshoot > 0.05,
        "with the limit as a wrapper, the wound-up integrator should overshoot by more than 5%",
    )?;
    check(
        inside_metrics.settling_time < outside_metrics.settling_time,
        "with the limit in the controller, the response should settle sooner than the wrapper's",
    )?;
    let errors = [small_metrics, inside_metrics, outside_metrics].map(|metrics| metrics.steady_state_error.abs());
    check(
        errors.iter().all(|&error| error < 0.01),
        "integral action should remove the steady-state error",
    )?;
    check(
        (tracked.automatic - tracked.manual).abs() < 0.05,
        "with tracking, the first automatic command should continue from the operator's",
    )?;
    check(
        (untracked.automatic - untracked.manual).abs() > 1.0,
        "without tracking, the first automatic command should jump",
    )?;
    Ok(())
}
