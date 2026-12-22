//! Pitch and roll control with INDI and control allocation, through a stuck elevator.
//!
//! The controller's aerodynamic model has 30% too little stability and damping, and 30% too much
//! control effectiveness. At 6 s the left elevator jams at 8°. Plain dynamic inversion is compared
//! with INDI, and both hand their demand to the same allocator, which knows which surface failed.
//!
//! Run it with `cargo run -p regulate-examples --example aircraft_indi`.

use std::error::Error;

use nalgebra::{Matrix2, Matrix2x4, Vector2, Vector4};
use regulate::allocation::{WlsConfig, weighted_least_squares};
use regulate::compensator::LowPass;
use regulate::nonlinear::{Indi, IndiMeasurement};
use regulate::plants::{Plant, rk4_step};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::aircraft::Aerodynamics;
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 5e-3;
/// Control periods simulated: 12 s.
const STEPS: u32 = 2_400;
/// The airspeed, in m/s.
const AIRSPEED: f64 = 60.0;
/// When the left elevator jams, in seconds.
const FAILURE_TIME: f64 = 6.0;
/// The angle at which it jams, in degrees.
const JAMMED_AT: f64 = 8.0;
/// The largest deflection of each surface, in degrees.
const TRAVEL: f64 = 20.0;
/// The time constant of the surfaces' actuators, in seconds.
const ACTUATOR_LAG: f64 = 0.04;
/// The cutoff $\omega_c$ of the filter on the measured acceleration, in rad/s: a lag of 20 ms.
const CUTOFF: f64 = 50.0;
/// The roll damping $L_p$, in 1/s.
const ROLL_DAMPING: f64 = 3.0;
/// The bandwidth of the rate loops, in rad/s.
const BANDWIDTH: f64 = 4.0;
/// The modelled over the real stability and damping: the model has 30% too little.
const STABILITY_SCALE: f64 = 0.7;
/// The modelled over the real effectiveness of the surfaces: the model has 30% too much.
const EFFECTIVENESS_SCALE: f64 = 1.3;

// --8<-- [start:effectiveness]
/// Roll and pitch acceleration per radian of each surface: left and right elevator, left and right
/// aileron.
const fn effectiveness() -> Matrix2x4<f64> {
    Matrix2x4::new(
        3.0, -3.0, 10.0, -10.0, //
        6.0, 6.0, 1.0, 1.0,
    )
}
// --8<-- [end:effectiveness]

/// The airframe's roll and pitch axes, with the surfaces' total roll and pitch accelerations as its
/// two inputs and the roll and pitch rates as its two outputs.
#[derive(Debug, Clone, Copy)]
struct Airframe;

impl Plant<f64> for Airframe {
    /// Angle of attack (rad), pitch rate and roll rate (rad/s).
    type State = [f64; 3];
    type Input = Vector2<f64>;
    type Output = Vector2<f64>;

    fn derivative(&self, state: &[f64; 3], control_acceleration: &Vector2<f64>) -> [f64; 3] {
        let [angle_of_attack, pitch_rate, roll_rate] = *state;
        let [angle_of_attack_rate, pitch_acceleration] =
            Aerodynamics::AIRFRAME.short_period(AIRSPEED, [angle_of_attack, pitch_rate], control_acceleration.y);
        let roll_acceleration = control_acceleration.x - ROLL_DAMPING * roll_rate;
        [angle_of_attack_rate, pitch_acceleration, roll_acceleration]
    }

    fn output(&self, state: &[f64; 3]) -> Vector2<f64> {
        let [_, pitch_rate, roll_rate] = *state;
        Vector2::new(roll_rate, pitch_rate)
    }
}

/// The aircraft: its rotational state and where its surfaces are.
#[derive(Debug, Clone, Copy, Default)]
struct Aircraft {
    /// The state of the [`Airframe`].
    state: [f64; 3],
    /// The surface deflections $\delta$, in radians.
    surfaces: Vector4<f64>,
}

impl Aircraft {
    /// The angle of attack and pitch rate, in rad and rad/s.
    const fn pitch(&self) -> [f64; 2] {
        let [angle_of_attack, pitch_rate, _] = self.state;
        [angle_of_attack, pitch_rate]
    }

    /// The roll and pitch rates, in rad/s.
    fn rates(&self) -> Vector2<f64> {
        Airframe.output(&self.state)
    }

    /// The roll and pitch accelerations, in rad/s².
    fn accelerations(&self) -> Vector2<f64> {
        let [_, pitch, roll] = Airframe.derivative(&self.state, &(effectiveness() * self.surfaces));
        Vector2::new(roll, pitch)
    }

    /// Moves the surfaces toward their commands, and the aircraft with them, for one period.
    fn step(&mut self, commands: &Vector4<f64>, jammed: bool) {
        let progress = 1.0 - (-TIME_STEP / ACTUATOR_LAG).exp();
        self.surfaces += (commands - self.surfaces) * progress;
        if jammed {
            self.surfaces.x = JAMMED_AT.to_radians();
        }
        self.state = rk4_step(&Airframe, &self.state, &(effectiveness() * self.surfaces), TIME_STEP);
    }
}

// --8<-- [start:allocate]
/// Shares a demanded roll and pitch acceleration among the surfaces that still work.
fn allocate(demand: &Vector2<f64>, jammed: bool) -> Result<Vector4<f64>, ControlError> {
    let mut effectiveness = effectiveness() * EFFECTIVENESS_SCALE;
    let mut demand = *demand;
    if jammed {
        // The jammed elevator still pushes. Take its moment off the demand, and stop using it.
        demand -= effectiveness.column(0) * JAMMED_AT.to_radians();
        effectiveness.column_mut(0).fill(0.0);
    }
    let config = WlsConfig {
        virtual_weights: Vector2::new(1.0, 1.0),
        actuator_weights: Vector4::repeat(1.0),
        preferred: Vector4::zeros(),
        priority: 1e3,
    };
    let limits = [OutputLimits::symmetric(TRAVEL.to_radians())?; 4];
    weighted_least_squares(&config, &effectiveness, &demand, &limits)
}
// --8<-- [end:allocate]

/// The roll and pitch rates commanded: pitch doublets, with the wings level.
fn setpoint(time: f64) -> Vector2<f64> {
    let pitch_rate = match time % 6.0 {
        phase if (1.0..2.5).contains(&phase) => 0.12,
        phase if (2.5..4.0).contains(&phase) => -0.12,
        _ => 0.0,
    };
    Vector2::new(0.0, pitch_rate)
}

/// The rates and surfaces over a flight.
#[derive(Debug, Default)]
struct Flight {
    /// The roll and pitch rates, in rad/s.
    rates: Vec<(f64, Vector2<f64>)>,
    /// The surface deflections, in radians.
    surfaces: Vec<(f64, Vector4<f64>)>,
}

impl Flight {
    /// The worst pitch-rate error in the last 0.3 s of each doublet command, in deg/s.
    ///
    /// `start` is when the 6 s pattern begins. By then each command has been held for 1.2 s.
    fn held_error(&self, start: f64) -> f64 {
        self.rates
            .iter()
            .filter(|(time, _)| {
                let phase = time - start;
                (2.2..2.5).contains(&phase) || (3.7..4.0).contains(&phase)
            })
            .map(|(time, rates)| (rates.y - setpoint(*time).y).abs().to_degrees())
            .fold(0.0, f64::max)
    }

    /// The largest roll rate after the failure, in deg/s.
    fn worst_roll(&self) -> f64 {
        self.rates
            .iter()
            .map(|(_, rates)| rates.x.abs().to_degrees())
            .fold(0.0, f64::max)
    }
}

/// Flies the doublets with a law from the desired acceleration and the aircraft to a demand.
fn fly(
    mut law: impl FnMut(&Vector2<f64>, &Aircraft) -> Result<Vector2<f64>, ControlError>,
) -> Result<Flight, ControlError> {
    let mut aircraft = Aircraft::default();
    let mut flight = Flight::default();
    for step in 0..=STEPS {
        let time = f64::from(step) * TIME_STEP;
        let jammed = time >= FAILURE_TIME;
        flight.rates.push((time, aircraft.rates()));
        flight.surfaces.push((time, aircraft.surfaces));
        let desired_acceleration = (setpoint(time) - aircraft.rates()) * BANDWIDTH;
        let demand = law(&desired_acceleration, &aircraft)?;
        let commands = allocate(&demand, jammed)?;
        aircraft.step(&commands, jammed);
    }
    Ok(flight)
}

/// Draws the rates of both flights and the surfaces of the INDI one.
fn save_figures(options: Options, inversion: &Flight, incremental: &Flight) -> std::io::Result<()> {
    let axis = |flight: &Flight, pick: fn(&Vector2<f64>) -> f64| {
        flight
            .rates
            .iter()
            .map(|(time, rates)| (*time, pick(rates).to_degrees()))
            .collect::<Vec<_>>()
    };
    let command = incremental
        .rates
        .iter()
        .map(|(time, _)| (*time, setpoint(*time).y.to_degrees()));
    options.save(
        "aircraft_indi",
        &Figure::new("time (s)", "pitch rate (deg/s)")
            .line("command", Color::Black, command)
            .line("plain inversion", Color::Orange, axis(inversion, |rates| rates.y))
            .line("INDI", Color::Blue, axis(incremental, |rates| rates.y))
            .legend(Corner::UpperRight)
            .panel("roll rate (deg/s)")
            .line("", Color::Orange, axis(inversion, |rates| rates.x))
            .line("", Color::Blue, axis(incremental, |rates| rates.x)),
    )?;
    let surface = |pick: fn(&Vector4<f64>) -> f64| {
        incremental
            .surfaces
            .iter()
            .map(|(time, surfaces)| (*time, pick(surfaces).to_degrees()))
            .collect::<Vec<_>>()
    };
    options.save(
        "aircraft_surfaces",
        &Figure::new("time (s)", "elevators (deg)")
            .line("left, jams at 6 s", Color::Orange, surface(|surfaces| surfaces.x))
            .line("right", Color::Blue, surface(|surfaces| surfaces.y))
            .legend(Corner::LowerLeft)
            .panel("ailerons (deg)")
            .line("left", Color::Orange, surface(|surfaces| surfaces.z))
            .line("right", Color::Blue, surface(|surfaces| surfaces.w))
            .legend(Corner::LowerLeft),
    )?;
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let airframe = Aerodynamics::AIRFRAME;
    let model = Aerodynamics {
        lift: STABILITY_SCALE * airframe.lift,
        stability: STABILITY_SCALE * airframe.stability,
        damping: STABILITY_SCALE * airframe.damping,
        elevator: EFFECTIVENESS_SCALE * airframe.elevator,
    };

    // --8<-- [start:inversion]
    // Plain inversion: subtract the modelled dynamics from the desired acceleration.
    let inversion = fly(|desired, aircraft| {
        let [_, pitch] = model.short_period(AIRSPEED, aircraft.pitch(), 0.0);
        let roll = -STABILITY_SCALE * ROLL_DAMPING * aircraft.rates().x;
        Ok(desired - Vector2::new(roll, pitch))
    })?;
    // --8<-- [end:inversion]

    // --8<-- [start:indi]
    // INDI: start from what the surfaces give now, and add what is missing. The allocator inverts
    // the effectiveness, so here G = I and the actuator is the modelled moment.
    let authority = OutputLimits::symmetric(10.0)?;
    let mut indi = Indi::new(Matrix2::identity(), [authority; 2])?;
    // One filter design for all four, so that they are equally late.
    let mut filters = [LowPass::new(CUTOFF)?; 4];
    let modelled_effectiveness = effectiveness() * EFFECTIVENESS_SCALE;
    let incremental = fly(|desired, aircraft| {
        let acceleration = aircraft.accelerations();
        let moment = modelled_effectiveness * aircraft.surfaces;
        let mut samples = [acceleration.x, acceleration.y, moment.x, moment.y];
        for (filter, sample) in filters.iter_mut().zip(&mut samples) {
            *sample = filter.update(*sample, TIME_STEP)?;
        }
        let [roll, pitch, roll_moment, pitch_moment] = samples;
        let measurement = IndiMeasurement {
            acceleration: Vector2::new(roll, pitch),
            actuator: Vector2::new(roll_moment, pitch_moment),
        };
        indi.update(desired, &measurement, TIME_STEP)
    })?;
    // --8<-- [end:indi]

    println!("{:<34} {:>16} {:>12}", "", "plain inversion", "INDI");
    for (label, plain, increment) in [
        (
            "held pitch error, all working",
            inversion.held_error(0.0),
            incremental.held_error(0.0),
        ),
        (
            "held pitch error, elevator jammed",
            inversion.held_error(6.0),
            incremental.held_error(6.0),
        ),
        (
            "largest roll rate at the failure",
            inversion.worst_roll(),
            incremental.worst_roll(),
        ),
    ] {
        println!("{label:<34} {plain:>10.2} deg/s {increment:>6.2} deg/s");
    }
    save_figures(options, &inversion, &incremental)?;

    for start in [0.0, 6.0] {
        check(
            incremental.held_error(start) < 0.3 * inversion.held_error(start),
            "INDI should hold the commanded pitch rate much better than inversion",
        )?;
    }
    check(
        incremental.worst_roll() < 2.0,
        "the failure should not roll the aircraft",
    )
}
