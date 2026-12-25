//! Holds a heading and a speed, with two propellers side by side or with one and a rudder.
//!
//! A [`HeadingLoop`] in a [`Cascade`] asks for a torque, a PI loop with the drag as feedforward asks
//! for a thrust, and the allocation makes actuator commands of the two. Where it can't give both, the
//! weights say which comes first, and the loops hear what was missing.
//!
//! Run it with `cargo run -p regulate-examples --example heading_and_speed`.

use std::error::Error;

use nalgebra::{Matrix2, Vector2};
use regulate::allocation::{WlsConfig, weighted_least_squares};
use regulate::limits::Saturation;
use regulate::loops::{Cascade, HeadingLoop, Inhibit};
use regulate::pid::{Gains, Pid};
use regulate::plants::Plant;
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::boat::{Hull, RudderBoat, TwinPropellerBoat};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};
use regulate_examples::hold;

/// The control period, in seconds.
const TIME_STEP: f64 = 0.05;
/// Control periods simulated: 120 s.
const STEPS: u32 = 2_400;
/// The fastest turn that is asked for, in rad/s.
const MAX_TURN_RATE: f64 = 0.4;
/// What one propeller of the pair gives at most, ahead and astern, in N.
const PROPELLER: (f64, f64) = (60.0, -40.0);
/// The rudder's largest angle, in radians.
const MAX_RUDDER: f64 = 0.6;
/// How much of the drag the feedforward knows.
const KNOWN_DRAG: f64 = 0.8;

/// The heading, in degrees, and the speed, in m/s, that are wanted from a time on, in seconds.
const PLAN: [(f64, f64, f64); 5] = [
    (0.0, 170.0, 2.0),
    (20.0, -170.0, 2.0), // 20 degrees to the right, across 180
    (40.0, -60.0, 3.0),  // a wide turn, and nearly all the thrust there is
    (75.0, -60.0, 5.0),  // more than the propellers can give
    (95.0, -60.0, 1.5),
];

/// The wanted heading, in radians, and speed at a time.
fn wanted(time: f64) -> (f64, f64) {
    PLAN.iter()
        .rev()
        .find(|(start, ..)| *start <= time)
        .map_or((0.0, 0.0), |(_, heading, speed)| (heading.to_radians(), *speed))
}

// --8<-- [start:loops]
/// The loops that ask for a torque and a thrust.
struct Steering {
    /// From a heading to a turn rate, and from that to a torque.
    turning: Cascade<HeadingLoop<f64>, Pid<f64>>,
    /// From a speed to a thrust.
    speed: Pid<f64>,
}

impl Steering {
    fn new() -> Result<Self, ControlError> {
        let heading = HeadingLoop::new(0.25, OutputLimits::symmetric(MAX_TURN_RATE)?)?;
        let turn_rate = Pid::new(Gains::parallel(42.0, 42.0, 0.0)?, OutputLimits::symmetric(40.0)?);
        Ok(Self {
            turning: Cascade::new(heading, turn_rate),
            speed: Pid::new(Gains::parallel(80.0, 40.0, 0.0)?, OutputLimits::new(-80.0, 120.0)?),
        })
    }

    /// Returns the torque and the thrust to ask for.
    fn demand(
        &mut self,
        (heading_setpoint, speed_setpoint): (f64, f64),
        (heading, turn_rate, speed): (f64, f64, f64),
    ) -> Result<Vector2<f64>, ControlError> {
        let drag = KNOWN_DRAG * Hull::DINGHY.drag(speed_setpoint);
        Ok(Vector2::new(
            self.turning
                .update(&heading_setpoint, &(heading, turn_rate), TIME_STEP)?,
            self.speed
                .update_with_feedforward(speed_setpoint, speed, drag, TIME_STEP)?,
        ))
    }

    /// Tells the loops what the actuators could not give, so that they don't wind up.
    fn note_given(&mut self, demand: &Vector2<f64>, given: &Vector2<f64>) {
        self.turning.inhibit(shortfall(demand.x, given.x));
        self.speed.inhibit(shortfall(demand.y, given.y));
    }
}

/// Which limit kept a demand from being met. The allocation is never exact, so a rest is ignored.
fn shortfall(demand: f64, given: f64) -> Saturation {
    if (demand - given).abs() < 0.1 {
        Saturation::Unsaturated
    } else {
        Saturation::from_commands(demand, given)
    }
}
// --8<-- [end:loops]

// --8<-- [start:allocate]
/// Which of the two demands to meet when the actuators can't give both.
#[derive(Clone, Copy)]
enum Priority {
    Turning,
    Speed,
}

/// Shares a torque and a thrust out among two actuators.
fn allocate(
    priority: Priority,
    effectiveness: &Matrix2<f64>,
    demand: &Vector2<f64>,
    limits: &[OutputLimits<f64>; 2],
) -> Result<Vector2<f64>, ControlError> {
    let config = WlsConfig {
        virtual_weights: match priority {
            Priority::Turning => Vector2::new(30.0, 1.0),
            Priority::Speed => Vector2::new(1.0, 30.0),
        },
        actuator_weights: Vector2::repeat(1.0),
        preferred: Vector2::zeros(),
        priority: 1e4,
    };
    weighted_least_squares(&config, effectiveness, demand, limits)
}
// --8<-- [end:allocate]

/// One control period of a run.
#[derive(Debug, Clone, Copy)]
struct Sample {
    time: f64,
    /// The heading, in radians, not wrapped.
    heading: f64,
    turn_rate: f64,
    speed: f64,
}

/// Runs a boat through the plan. `motion` picks the heading, the turn rate and the speed out of its
/// state, and `command` makes actuator commands of a demand and says what they give.
fn run<P: Plant<f64, Input = [f64; 2]>>(
    boat: &P,
    mut state: P::State,
    motion: impl Fn(&P::State) -> (f64, f64, f64),
    mut command: impl FnMut(&P::State, &Vector2<f64>) -> Result<(Vector2<f64>, Vector2<f64>), ControlError>,
) -> Result<Vec<Sample>, ControlError> {
    let mut steering = Steering::new()?;
    let mut samples = Vec::new();
    for step in 0..STEPS {
        let time = f64::from(step) * TIME_STEP;
        let (heading, turn_rate, speed) = motion(&state);
        let demand = steering.demand(wanted(time), (heading, turn_rate, speed))?;
        let (actuators, given) = command(&state, &demand)?;
        steering.note_given(&demand, &given);
        samples.push(Sample {
            time,
            heading,
            turn_rate,
            speed,
        });
        state = hold(boat, &state, &actuators.into(), TIME_STEP, 5);
    }
    Ok(samples)
}

/// The boat with two propellers.
fn twin_propellers(priority: Priority) -> Result<Vec<Sample>, ControlError> {
    let boat = TwinPropellerBoat::DINGHY;
    // --8<-- [start:twin]
    // Rows: torque and thrust. Columns: the left and the right propeller.
    let effectiveness = Matrix2::new(
        boat.arm, -boat.arm, //
        1.0, 1.0,
    );
    let limits = [OutputLimits::new(PROPELLER.1, PROPELLER.0)?; 2];
    // --8<-- [end:twin]
    let start = [170.0_f64.to_radians(), 0.0, 0.0];
    run(
        &boat,
        start,
        |[heading, turn_rate, speed]| (*heading, *turn_rate, *speed),
        |_, demand| {
            let thrusts = allocate(priority, &effectiveness, demand, &limits)?;
            Ok((thrusts, effectiveness * thrusts))
        },
    )
}

/// The boat with a propeller and a rudder.
fn propeller_and_rudder() -> Result<Vec<Sample>, ControlError> {
    let boat = RudderBoat::DINGHY;
    let mut thrust = 0.0;
    run(
        &boat,
        [170.0_f64.to_radians(), 0.0, 0.0, 0.0],
        |[heading, turn_rate, speed, _]| (*heading, *turn_rate, *speed),
        |[_, _, speed, _], demand| {
            // --8<-- [start:rudder]
            // Columns: the propeller and the rudder, whose effect depends on the flow past it.
            let effectiveness = Matrix2::new(
                0.0,
                boat.rudder_effectiveness(*speed, thrust), //
                1.0,
                0.0,
            );
            let limits = [OutputLimits::new(-80.0, 120.0)?, OutputLimits::symmetric(MAX_RUDDER)?];
            // --8<-- [end:rudder]
            let commands = allocate(Priority::Turning, &effectiveness, demand, &limits)?;
            thrust = commands.x;
            Ok((commands, effectiveness * commands))
        },
    )
}

/// The time from `start` to the first sample from which the heading stays within `band` degrees of -60°
/// until the run ends, or `None` if the run ends outside the band.
fn settling_time(samples: &[Sample], start: f64, band: f64) -> Option<f64> {
    samples
        .iter()
        .rev()
        .take_while(|sample| sample.time >= start && (sample.heading.to_degrees() - 300.0).abs() <= band)
        .last()
        .map(|settled| settled.time - start)
}

/// The smallest and largest value of a run over a stretch of time.
fn range(samples: &[Sample], (start, end): (f64, f64), pick: fn(&Sample) -> f64) -> (f64, f64) {
    samples
        .iter()
        .filter(|sample| (start..end).contains(&sample.time))
        .map(pick)
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), value| {
            (low.min(value), high.max(value))
        })
}

/// The points of a line in a chart.
fn points(samples: &[Sample], pick: fn(&Sample) -> f64) -> Vec<(f64, f64)> {
    samples.iter().map(|sample| (sample.time, pick(sample))).collect()
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let turning_first = twin_propellers(Priority::Turning)?;
    let speed_first = twin_propellers(Priority::Speed)?;
    let rudder = propeller_and_rudder()?;
    let runs = [
        ("two propellers, turning first", &turning_first),
        ("two propellers, speed first", &speed_first),
        ("propeller and rudder", &rudder),
    ];

    println!(
        "{:<32} {:>16} {:>16} {:>18}",
        "wide turn at 40 s", "within 5 deg", "lowest 41-75 s", "lowest 95-120 s"
    );
    for (label, samples) in runs {
        let (slowest, _) = range(samples, (41.0, 75.0), |sample| sample.speed);
        let (undershoot, _) = range(samples, (95.0, 120.0), |sample| sample.speed);
        let settled = settling_time(samples, 40.0, 5.0).map_or_else(|| "never".into(), |time| format!("{time:.2} s"));
        println!("{label:<32} {settled:>16} {slowest:>12.2} m/s {undershoot:>14.2} m/s");
    }

    let degrees = |sample: &Sample| sample.heading.to_degrees();
    let speed = |sample: &Sample| sample.speed;
    let steps = |pick: fn((f64, f64)) -> f64| {
        (0..STEPS)
            .map(|step| f64::from(step) * TIME_STEP)
            .map(|time| (time, pick(wanted(time))))
            .collect::<Vec<_>>()
    };
    options.save(
        "heading_and_speed",
        &Figure::new("time (s)", "heading (deg)")
            .line(
                "wanted",
                Color::Black,
                steps(|(heading, _)| heading.to_degrees().rem_euclid(360.0)),
            )
            .line(
                "two propellers, turning first",
                Color::Blue,
                points(&turning_first, degrees),
            )
            .line(
                "two propellers, speed first",
                Color::Orange,
                points(&speed_first, degrees),
            )
            .line("propeller and rudder", Color::Green, points(&rudder, degrees))
            .legend(Corner::LowerRight)
            .panel("speed (m/s)")
            .line("", Color::Black, steps(|(_, speed)| speed))
            .line("", Color::Blue, points(&turning_first, speed))
            .line("", Color::Orange, points(&speed_first, speed))
            .line("", Color::Green, points(&rudder, speed)),
    )?;

    for (label, samples) in runs {
        let heading = |from, to| range(samples, (from, to), |sample| sample.heading.to_degrees());
        let speed = |from, to| range(samples, (from, to), |sample| sample.speed);
        let (left, right) = heading(20.0, 40.0);
        check(
            left > 169.0 && right < 192.0,
            &format!("{label}: turn the short way across 180"),
        )?;
        for (from, to, wanted_heading) in [(35.0, 40.0, 190.0), (70.0, 75.0, 300.0), (110.0, 120.0, 300.0)] {
            let (low, high) = heading(from, to);
            check(
                (low - wanted_heading).abs() < 1.0 && (high - wanted_heading).abs() < 1.0,
                &format!("{label}: hold the heading {wanted_heading}, not {low} to {high}"),
            )?;
        }
        for (from, to, wanted_speed) in [(15.0, 20.0, 2.0), (70.0, 75.0, 3.0), (110.0, 120.0, 1.5)] {
            let (low, high) = speed(from, to);
            check(
                (low - wanted_speed).abs() < 0.03 && (high - wanted_speed).abs() < 0.03,
                &format!("{label}: hold {wanted_speed} m/s, not {low} to {high}"),
            )?;
        }
        let (slowest, fastest) = range(samples, (0.0, 120.0), |sample| sample.turn_rate);
        check(
            slowest > -1.1 * MAX_TURN_RATE && fastest < 1.1 * MAX_TURN_RATE,
            &format!("{label}: turn no faster than allowed, not {fastest}"),
        )?;
        check(
            // The feedforward leaves a fifth of the drag to the integral, which takes a while to let go.
            speed(95.0, 120.0).0 > 1.35,
            &format!("{label}: no windup from the speed it can't reach"),
        )?;
    }
    let (Some(turning), Some(speed)) = (
        settling_time(&turning_first, 40.0, 5.0),
        settling_time(&speed_first, 40.0, 5.0),
    ) else {
        return Err("a boat never settles after the wide turn".into());
    };
    check(turning < speed, "turning first should turn faster")
}
