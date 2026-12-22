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
//! Run it with `cargo run -p regulate-examples --example dc_motor_speed`.

use std::error::Error;

use regulate::metrics::StepMetrics;
use regulate::pid::Pid;
use regulate::plants::{DcMotor, Plant};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::dc_motor::{HOBBY_MOTOR, SUPPLY_VOLTAGE};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, print_metrics, print_metrics_header, simulate};
use regulate_examples::hold;

/// The controller's period $\Delta t$, in seconds: a 1 kHz loop.
const TIME_STEP: f64 = 1e-3;
/// RK4 sub-steps of the motor per control period, with the voltage held across them.
const PLANT_SUBSTEPS: u16 = 10;
/// Control periods simulated per step response: 1 s, long enough for the last sample to be the
/// final value.
const STEPS: u32 = 1_000;
/// One trace row every this many periods.
const ROW_EVERY: u32 = 50;
/// The small speed step, in rad/s: its first command, $k_p r = 5$ V, is inside the supply.
const SMALL_STEP: f64 = 50.0;
/// The large speed step, in rad/s (about 2900 rpm): it saturates the supply for about 35 ms.
const LARGE_STEP: f64 = 300.0;
/// The closed-loop time constant the PI gains are designed for, in seconds.
const CLOSED_LOOP_TIME_CONSTANT: f64 = 0.02;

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
    simulate(motor, [0.0, 0.0], TIME_STEP, STEPS, |_, state| {
        let command = controller.update(&setpoint, &motor.output(&state), TIME_STEP)?;
        Ok(supply.clamp(command))
    })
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
        state = hold(motor, &state, &manual, TIME_STEP, PLANT_SUBSTEPS);
    }
    let automatic = controller.update(&setpoint, &motor.output(&state), TIME_STEP)?;
    Ok(Transfer { manual, automatic })
}
// --8<-- [end:transfer]

/// The first half second of a response, where everything happens.
fn first_half(points: impl Iterator<Item = (f64, f64)>) -> impl Iterator<Item = (f64, f64)> {
    points.take_while(|&(time, _)| time <= 0.5)
}

/// Draws the large step with the limit in the controller and as a wrapper.
fn save_figure(options: Options, inside: &Response, outside: &Response) -> std::io::Result<()> {
    options.save(
        "dc_motor_speed",
        &Figure::new("time (s)", "speed (rad/s)")
            .line("setpoint", Color::Black, [(0.0, LARGE_STEP), (0.5, LARGE_STEP)])
            .line("limit as wrapper", Color::Orange, first_half(outside.output_points()))
            .line("limit in controller", Color::Blue, first_half(inside.output_points()))
            .legend(Corner::LowerRight)
            .panel("voltage (V)")
            .line("", Color::Orange, first_half(outside.command_points()))
            .line("", Color::Blue, first_half(inside.command_points()))
            .limit("supply", SUPPLY_VOLTAGE)
            .legend(Corner::UpperRight),
    )?;
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let motor = HOBBY_MOTOR.plant()?;
    let gains = HOBBY_MOTOR.pi_gains(CLOSED_LOOP_TIME_CONSTANT)?;
    let supply = OutputLimits::symmetric(SUPPLY_VOLTAGE)?;

    // A first-order lag with time constant τ rises from 10% to 90% in τ ln 9 and enters the 2%
    // band at τ ln 50.
    let design_rise_time = CLOSED_LOOP_TIME_CONSTANT * 9.0_f64.ln();
    let design_settling_time = CLOSED_LOOP_TIME_CONSTANT * 50.0_f64.ln();
    let small = step_response(&mut Pid::new(gains, supply), &motor, SMALL_STEP)?;
    let small_metrics = small.metrics(SMALL_STEP)?;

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
    let inside_metrics = inside.metrics(LARGE_STEP)?;
    let outside_metrics = outside.metrics(LARGE_STEP)?;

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
    let samples = inside.times.iter().zip(&inside.outputs).zip(&inside.commands);
    let wrapped_samples = outside.outputs.iter().zip(&outside.commands);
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
    print_metrics_header();
    print_metrics(
        "design (first-order lag)",
        &StepMetrics {
            rise_time: design_rise_time,
            overshoot: 0.0,
            settling_time: design_settling_time,
            steady_state_error: 0.0,
        },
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
    save_figure(options, &inside, &outside)?;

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
