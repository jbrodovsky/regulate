//! A quadrotor tracking a horizontal circle, composed from generic geometric blocks.
//!
//! regulate has no multirotor controller. A body that can push only along one axis is wired from
//! three generic blocks, after Lee, Leok and McClamroch's geometric control on SE(3):
//!
//! 1. A [`TranslationController`] turns the position error into the world-frame force $f_d$ that
//!    drives a point mass along the reference.
//! 2. A [`PointingFrame`] builds the attitude reference that points the thrust axis (body $+z$)
//!    along $f_d$, with body $+x$ turned toward a fixed heading, and the reference's body rate and
//!    acceleration from the derivatives of $f_d$.
//! 3. An [`AttitudeController`] tracks that reference, and the thrust is $f_d$ projected on the
//!    body's thrust axis.
//!
//! The derivatives of $f_d$ come from the reference trajectory alone (differential flatness):
//! $\dot{f}_d = m x_d^{(3)}$ and $\ddot{f}_d = m x_d^{(4)}$. That is exact on the reference. Off
//! it, the rate and acceleration feedforward miss a term proportional to the tracking error, which
//! the attitude loop absorbs because it is ten times faster than the translational loop.
//!
//! The quadrotor starts at rest at the origin, tilted 0.6 rad about $x$, 3.6 m from the start of a
//! circle of radius 2 m at 3 m altitude, flown at 1 rad/s. After 10 s of settling, it must track
//! the circle for 10 s within 1 mm of position and 1 mrad of attitude; the example exits with an
//! error otherwise.
//!
//! Run it with `cargo run -p regulate-examples --example quadrotor_circle`.

use std::error::Error;

use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use regulate::geometric::{
    AttitudeController, AttitudeGains, AttitudeReference, AttitudeState, PointingFrame, PositionGains,
    TranslationController, TranslationReference, TranslationState, VectorDerivatives,
};
use regulate::{Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};

/// The controller's period $\Delta t$, in seconds: both loops run at 1 kHz.
const TIME_STEP: f64 = 1e-3;
/// Control periods before tracking is checked: 10 s.
const SETTLING_STEPS: u32 = 10_000;
/// Control periods over which tracking is checked: 10 s.
const TRACKING_STEPS: u32 = 10_000;
/// One trace row every this many periods.
const ROW_EVERY: u32 = 1_000;

/// The quadrotor's mass $m$, in kg.
const MASS: f64 = 1.5;
/// The principal moments of inertia $J$ about body $x$, $y$ and $z$, in kg·m².
const PRINCIPAL_INERTIA: [f64; 3] = [0.02, 0.02, 0.04];
/// The largest principal moment, in kg·m²: the attitude gains are designed on it.
const DESIGN_INERTIA: f64 = 0.04;
/// The magnitude of gravity $\lVert g \rVert$, in m/s². The world frame is $z$ up.
const GRAVITY: f64 = 9.81;

/// The circle's radius $r$, in metres.
const RADIUS: f64 = 2.0;
/// The rate $\omega$ at which the circle is flown, in rad/s.
const CIRCLE_RATE: f64 = 1.0;
/// The circle's altitude $h$, in metres.
const ALTITUDE: f64 = 3.0;
/// The initial tilt about world $x$, in radians: inside the 90° region of Lee's theorem.
const INITIAL_TILT: f64 = 0.6;

/// The translational loop's natural frequency $\omega_n$, in rad/s.
const TRANSLATION_FREQUENCY: f64 = 2.0;
/// The translational loop's damping ratio $\zeta$.
const TRANSLATION_DAMPING: f64 = 1.0;
/// The attitude loop's natural frequency $\omega_n$ on the design inertia, in rad/s: ten times the
/// translational loop's.
const ATTITUDE_FREQUENCY: f64 = 20.0;
/// The attitude loop's damping ratio $\zeta$ on the design inertia.
const ATTITUDE_DAMPING: f64 = 0.8;

/// The force limit on each world axis, in N. On the circle the reference force
/// $m(\ddot{x}_d - g)$ is at most $m \sqrt{(r\omega^2)^2 + \lVert g \rVert^2} \approx 15$ N, so the
/// limits never clip it there and the flatness feedforward stays exact.
const FORCE_LIMIT: f64 = 40.0;
/// The smallest upward force the translational loop may command, in N. It keeps $f_d$ away from
/// zero, where the pointing reference's rates grow as $1 / \lVert f_d \rVert$, and above the
/// horizon. The level circle needs $m \lVert g \rVert \approx 14.7$ N upward, so it never clips the
/// reference.
const MIN_LIFT: f64 = 3.0;
/// The largest thrust the rotors can produce, in N.
const MAX_THRUST: f64 = 40.0;
/// The torque limit about each body axis, in N·m.
const TORQUE_LIMIT: f64 = 2.0;

/// The largest position error allowed while tracking, in metres.
const POSITION_BOUND: f64 = 1e-3;
/// The largest attitude error allowed while tracking, in radians.
const ATTITUDE_BOUND: f64 = 1e-3;

/// The reference trajectory at one instant, through its fourth derivative.
#[derive(Debug, Clone, Copy)]
struct Waypoint {
    /// The position $x_d$, velocity $\dot{x}_d$ and acceleration $\ddot{x}_d$.
    reference: TranslationReference<f64>,
    /// The jerk $x_d^{(3)}$, in m/s³.
    jerk: Vector3<f64>,
    /// The snap $x_d^{(4)}$, in m/s⁴.
    snap: Vector3<f64>,
}

/// Returns the circle at time $t$: radius $r$, altitude $h$, flown at $\omega$.
///
/// ```math
/// x_d(t) = \begin{bmatrix} r \cos\omega t & r \sin\omega t & h \end{bmatrix}^\top
/// ```
fn circle(time: f64) -> Waypoint {
    let (sine, cosine) = (CIRCLE_RATE * time).sin_cos();
    let radial = Vector3::new(cosine, sine, 0.0);
    let tangential = Vector3::new(-sine, cosine, 0.0);
    // The n-th derivative has magnitude r ω^n.
    let magnitude = |order: i32| RADIUS * CIRCLE_RATE.powi(order);
    Waypoint {
        reference: TranslationReference {
            position: radial * RADIUS + Vector3::new(0.0, 0.0, ALTITUDE),
            velocity: tangential * magnitude(1),
            acceleration: -radial * magnitude(2),
        },
        jerk: -tangential * magnitude(3),
        snap: radial * magnitude(4),
    }
}

/// The worst tracking errors after the settling window, and a trace of the run.
#[derive(Debug, Default)]
struct Tracking {
    /// The path $(x, y)$ flown over the ground, in metres.
    path: Vec<(f64, f64)>,
    /// The position error over time, in metres.
    position_error: Vec<(f64, f64)>,
    /// The attitude error over time, in radians.
    attitude_error: Vec<(f64, f64)>,
    /// The thrust over time, in N.
    thrust: Vec<(f64, f64)>,
    /// The largest position error $\lVert x - x_d \rVert$ while tracking, in metres.
    worst_position: f64,
    /// The largest attitude error, the angle from $R$ to $R_d$, while tracking, in radians.
    worst_attitude: f64,
}

impl Tracking {
    /// Records the errors of one control period, and prints a trace row every [`ROW_EVERY`] periods.
    fn record(
        &mut self,
        step: u32,
        quadrotor: &Quadrotor,
        waypoint: &Waypoint,
        reference: &AttitudeReference<f64>,
        thrust: f64,
    ) {
        let position_error = (quadrotor.position - waypoint.reference.position).norm();
        let attitude_error = quadrotor.attitude.attitude.angle_to(&reference.attitude);
        let time = f64::from(step) * TIME_STEP;
        self.path.push((quadrotor.position.x, quadrotor.position.y));
        self.position_error.push((time, position_error));
        self.attitude_error.push((time, attitude_error));
        self.thrust.push((time, thrust));
        if step >= SETTLING_STEPS {
            self.worst_position = self.worst_position.max(position_error);
            self.worst_attitude = self.worst_attitude.max(attitude_error);
        }
        if step.is_multiple_of(ROW_EVERY) {
            println!("{time:>4.0} s {position_error:>14.6} m {attitude_error:>12.6} rad {thrust:>8.3} N");
        }
    }
}

/// The quadrotor as a rigid body that thrusts along body $+z$.
///
/// ```math
/// m \ddot{x} = f R e_3 + m g, \qquad
/// J \dot{\Omega} + \Omega \times J \Omega = M, \qquad
/// \dot{R} = R \hat{\Omega}
/// ```
#[derive(Debug, Clone, Copy)]
struct Quadrotor {
    /// The position $x$, in metres.
    position: Vector3<f64>,
    /// The velocity $\dot{x}$, in m/s.
    velocity: Vector3<f64>,
    /// The attitude $R$ and body rate $\Omega$.
    attitude: AttitudeState<f64>,
}

impl Quadrotor {
    /// Advances the body by one period with the thrust $f$ and torque $M$ held.
    ///
    /// The translation is exact for the held acceleration $a$:
    /// $x \leftarrow x + \dot{x} \Delta t + a \Delta t^2 / 2$, then $\dot{x} \leftarrow \dot{x} + a \Delta t$.
    /// Semi-implicit Euler here would leave the velocity half a step behind, an offset the
    /// velocity feedback turns into about 1 mm of position error on the circle. The rotation is
    /// semi-implicit Euler: the body rate first, then the attitude from the new rate.
    fn step(&mut self, thrust: f64, torque: &Vector3<f64>, inertia: &Matrix3<f64>, inverse_inertia: &Matrix3<f64>) {
        let gravity = Vector3::new(0.0, 0.0, -GRAVITY);
        let acceleration = self.attitude.attitude * Vector3::z() * (thrust / MASS) + gravity;
        self.position += self.velocity * TIME_STEP + acceleration * (0.5 * TIME_STEP * TIME_STEP);
        self.velocity += acceleration * TIME_STEP;
        let rate = self.attitude.angular_velocity;
        let angular_acceleration = inverse_inertia * (torque - rate.cross(&(inertia * rate)));
        self.attitude.angular_velocity += angular_acceleration * TIME_STEP;
        self.attitude.attitude *= UnitQuaternion::from_scaled_axis(self.attitude.angular_velocity * TIME_STEP);
    }
}

/// Draws the path over the ground, and the errors and thrust while it settles.
fn save_figures(options: Options, tracking: &Tracking) -> std::io::Result<()> {
    let circle_points = (0..=360_u32).map(|degree| {
        let waypoint = circle(f64::from(degree).to_radians() / CIRCLE_RATE);
        (waypoint.reference.position.x, waypoint.reference.position.y)
    });
    options.save(
        "quadrotor_path",
        &Figure::new("x (m)", "y (m)")
            .line("reference", Color::Black, circle_points)
            .line("quadrotor", Color::Blue, tracking.path.iter().copied())
            .legend(Corner::UpperRight)
            .equal_axes(),
    )?;
    let settling = |points: &[(f64, f64)]| -> Vec<(f64, f64)> {
        points.iter().copied().take_while(|&(time, _)| time <= 6.0).collect()
    };
    options.save(
        "quadrotor_errors",
        &Figure::new("time (s)", "position error (m)")
            .line("", Color::Blue, settling(&tracking.position_error))
            .panel("attitude error (rad)")
            .line("", Color::Blue, settling(&tracking.attitude_error))
            .panel("thrust (N)")
            .line("", Color::Blue, settling(&tracking.thrust))
            .limit("limit", MAX_THRUST)
            .legend(Corner::UpperRight),
    )?;
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let inertia = Matrix3::from_diagonal(&Vector3::from(PRINCIPAL_INERTIA));
    let inverse_inertia = inertia.try_inverse().ok_or("the inertia should be invertible")?;
    let gravity = Vector3::new(0.0, 0.0, -GRAVITY);

    // k_x = m ω_n², k_v = 2ζ m ω_n: each axis of the position error is a designed second-order system.
    let position_gains = PositionGains {
        position: MASS * TRANSLATION_FREQUENCY.powi(2),
        velocity: 2.0 * TRANSLATION_DAMPING * MASS * TRANSLATION_FREQUENCY,
    };
    let mut translation = TranslationController::new(
        position_gains,
        MASS,
        gravity,
        [
            OutputLimits::symmetric(FORCE_LIMIT)?,
            OutputLimits::symmetric(FORCE_LIMIT)?,
            OutputLimits::new(MIN_LIFT, FORCE_LIMIT)?,
        ],
    )?;
    // k_R = J ω_n², k_Ω = 2ζ J ω_n on the largest inertia; the lighter axes are faster and better damped.
    let attitude_gains = AttitudeGains {
        attitude: DESIGN_INERTIA * ATTITUDE_FREQUENCY.powi(2),
        rate: 2.0 * ATTITUDE_DAMPING * DESIGN_INERTIA * ATTITUDE_FREQUENCY,
    };
    let mut attitude = AttitudeController::new(attitude_gains, inertia, [OutputLimits::symmetric(TORQUE_LIMIT)?; 3])?;

    let mut quadrotor = Quadrotor {
        position: Vector3::zeros(),
        velocity: Vector3::zeros(),
        attitude: AttitudeState {
            attitude: UnitQuaternion::from_scaled_axis(Vector3::x() * INITIAL_TILT),
            angular_velocity: Vector3::zeros(),
        },
    };

    println!("Quadrotor on a circle: r = {RADIUS} m at {ALTITUDE} m, {CIRCLE_RATE} rad/s, m = {MASS} kg, 1 kHz");
    println!(
        "translation: k_x = {:.2} N/m, k_v = {:.2} N.s/m; attitude: k_R = {:.2} N.m, k_omega = {:.3} N.m.s",
        position_gains.position, position_gains.velocity, attitude_gains.attitude, attitude_gains.rate
    );
    println!();
    println!(
        "{:>6} {:>16} {:>16} {:>10}",
        "time", "position error", "attitude error", "thrust"
    );

    let mut tracking = Tracking::default();
    // --8<-- [start:loop]
    // Thrust along body +z, body +x toward world +x.
    let thrust_axis = Vector3::z();
    let frame = PointingFrame::new(thrust_axis, Vector3::x())?;
    let heading = VectorDerivatives::constant(Vector3::x());
    for step in 0..SETTLING_STEPS + TRACKING_STEPS {
        let waypoint = circle(f64::from(step) * TIME_STEP);
        let state = TranslationState {
            position: quadrotor.position,
            velocity: quadrotor.velocity,
        };
        // 1. The world-frame force that drives a point mass along the circle.
        let force = translation.update(&waypoint.reference, &state, TIME_STEP)?;
        // 2. Point the thrust axis along it, with its derivatives from the reference alone.
        let pointing = VectorDerivatives {
            value: force,
            rate: waypoint.jerk * MASS,
            acceleration: waypoint.snap * MASS,
        };
        let reference = frame.reference(&pointing, &heading)?;
        // 3. Track that attitude, and thrust with the force's component along the thrust axis.
        let torque = attitude.update(&reference, &quadrotor.attitude, TIME_STEP)?;
        let thrust = force
            .dot(&(quadrotor.attitude.attitude * thrust_axis))
            .clamp(0.0, MAX_THRUST);
        tracking.record(step, &quadrotor, &waypoint, &reference, thrust);
        quadrotor.step(thrust, &torque, &inertia, &inverse_inertia);
    }
    // --8<-- [end:loop]

    println!();
    println!(
        "while tracking (last 10 s): worst position error {:.2e} m, worst attitude error {:.2e} rad",
        tracking.worst_position, tracking.worst_attitude
    );
    save_figures(options, &tracking)?;

    check(
        tracking.worst_position < POSITION_BOUND,
        "the quadrotor should track the circle within 1 mm",
    )?;
    check(
        tracking.worst_attitude < ATTITUDE_BOUND,
        "the quadrotor should track the pointing reference within 1 mrad",
    )?;
    Ok(())
}
