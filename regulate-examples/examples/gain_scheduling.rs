//! Gain scheduling: one roll-rate loop across a threefold range of airspeed.
//!
//! An aircraft's ailerons grow more effective with airspeed $V$: the roll rate $p$ follows the
//! aileron with a DC gain proportional to $V$ and a time constant proportional to $1 / V$. The
//! aileron itself lags its command. Gains designed at the lowest airspeed are well damped there and
//! oscillate at the highest. A schedule of gains designed at three airspeeds keeps the response the
//! same throughout.
//!
//! Run it with `cargo run -p regulate-examples --example gain_scheduling`.

use std::error::Error;

use regulate::loops::Schedule;
use regulate::pid::{Gains, Pid};
use regulate::plants::Plant;
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 2e-3;
/// Control periods simulated: 20 s.
const STEPS: u32 = 10_000;
/// The slowest airspeed, at the start of the run, in m/s.
const SLOW: f64 = 10.0;
/// The fastest airspeed, at the end of the run, in m/s.
const FAST: f64 = 30.0;
/// The aircraft's constant acceleration, in m/s².
const ACCELERATION: f64 = 1.0;
/// The roll rate commanded, in rad/s; its sign alternates.
const ROLL_RATE: f64 = 0.5;
/// How long each roll-rate command lasts, in seconds.
const COMMAND_PERIOD: f64 = 2.0;
/// The closed-loop time constant every design aims for, in seconds.
const CLOSED_LOOP_TIME_CONSTANT: f64 = 0.25;

/// The roll axis: state $x = [p, \delta, V]$, input the commanded aileron angle.
///
/// ```math
/// \tau(V) \dot{p} = K(V) \delta - p, \qquad
/// \tau_a \dot{\delta} = \delta_c - \delta, \qquad
/// \tau(V) = \frac{8}{V}, \quad K(V) = 0.2 V
/// ```
#[derive(Debug, Clone, Copy)]
struct RollAxis;

impl RollAxis {
    /// The aileron's time constant $\tau_a$, in seconds.
    const AILERON_LAG: f64 = 0.1;

    /// The roll mode's time constant $\tau(V)$, in seconds.
    fn time_constant(airspeed: f64) -> f64 {
        8.0 / airspeed
    }

    /// The steady roll rate per radian of aileron $K(V)$, in 1/s.
    fn gain(airspeed: f64) -> f64 {
        0.2 * airspeed
    }
}

impl Plant<f64> for RollAxis {
    type State = [f64; 3];
    type Input = f64;
    type Output = f64;

    fn derivative(&self, state: &[f64; 3], command: &f64) -> [f64; 3] {
        let [roll_rate, aileron, airspeed] = *state;
        [
            (Self::gain(airspeed) * aileron - roll_rate) / Self::time_constant(airspeed),
            (command - aileron) / Self::AILERON_LAG,
            ACCELERATION,
        ]
    }

    fn output(&self, state: &[f64; 3]) -> f64 {
        let [roll_rate, _, _] = *state;
        roll_rate
    }
}

// --8<-- [start:design]
/// Designs PI gains at one airspeed, cancelling the roll mode there.
fn design(airspeed: f64) -> Result<Gains<f64>, ControlError> {
    let integral_gain = 1.0 / (RollAxis::gain(airspeed) * CLOSED_LOOP_TIME_CONSTANT);
    Gains::parallel(integral_gain * RollAxis::time_constant(airspeed), integral_gain, 0.0)
}
// --8<-- [end:design]

/// The roll-rate command: a square wave.
fn setpoint(time: f64) -> f64 {
    if (time / (2.0 * COMMAND_PERIOD)).fract() < 0.5 {
        ROLL_RATE
    } else {
        -ROLL_RATE
    }
}

/// Runs the square wave while the aircraft accelerates, with gains from `gains_at` each step.
fn fly(gains_at: impl Fn(f64) -> Result<Gains<f64>, ControlError>) -> Result<Response, ControlError> {
    let mut controller = Pid::new(gains_at(SLOW)?, OutputLimits::symmetric(1.0)?);
    // --8<-- [start:loop]
    simulate(
        &RollAxis,
        [0.0, 0.0, SLOW],
        TIME_STEP,
        STEPS,
        |time, [roll_rate, _, airspeed]| {
            controller.set_gains(gains_at(airspeed)?);
            controller.update(&setpoint(time), &roll_rate, TIME_STEP)
        },
    )
    // --8<-- [end:loop]
}

/// The largest overshoot past the command in the last command period, as a fraction of the step.
fn final_overshoot(response: &Response) -> f64 {
    let last_command = 20.0 - COMMAND_PERIOD;
    let beyond = response
        .output_points()
        .filter(|&(time, _)| time >= last_command && time < 20.0)
        .fold(0.0, |worst: f64, (time, output)| {
            worst.max((output - setpoint(time)) * setpoint(time).signum())
        });
    beyond / (2.0 * ROLL_RATE)
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    // --8<-- [start:schedule]
    let middle = f64::midpoint(SLOW, FAST);
    let schedule = Schedule::new([SLOW, middle, FAST], [design(SLOW)?, design(middle)?, design(FAST)?])?;
    let scheduled = fly(|airspeed| schedule.evaluate(airspeed))?;
    let fixed = fly(|_| design(SLOW))?;
    // --8<-- [end:schedule]

    for airspeed in [SLOW, middle, FAST] {
        let gains = design(airspeed)?;
        println!(
            "{airspeed} m/s: k_p = {:.3}, k_i = {:.3}",
            gains.proportional(),
            gains.integral()
        );
    }
    println!("overshoot of the last step, near {FAST} m/s");
    println!("fixed gains:     {:.1} %", 1e2 * final_overshoot(&fixed));
    println!("scheduled gains: {:.1} %", 1e2 * final_overshoot(&scheduled));

    options.save(
        "gain_scheduling",
        &Figure::new("time (s)", "roll rate (rad/s)")
            .line(
                "setpoint",
                Color::Black,
                fixed.times.iter().map(|&time| (time, setpoint(time))),
            )
            .line("gains fixed at 10 m/s", Color::Orange, fixed.output_points())
            .line("scheduled gains", Color::Blue, scheduled.output_points())
            .y_range(-1.0..1.0)
            .legend(Corner::UpperLeft)
            .panel("airspeed (m/s)")
            .line("", Color::Black, [(0.0, SLOW), (20.0, FAST)]),
    )?;

    check(
        final_overshoot(&scheduled) < 0.12,
        "scheduled, the overshoot should stay under 12%",
    )?;
    check(
        final_overshoot(&fixed) > 2.0 * final_overshoot(&scheduled),
        "fixed gains should overshoot at least twice as much at the high airspeed",
    )
}
