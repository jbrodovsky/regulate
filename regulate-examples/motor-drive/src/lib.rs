//! A speed drive for a DC motor: everything but the pins.
//!
//! This part runs on any chip, and on the host against a simulated motor. The board is in
//! `main.rs`: which timers, which pins, and where the telemetry goes.
//!
//! - [`Drive`] turns encoder counts into H-bridge duty cycles, once per control period, and
//!   switches the motor off when something is wrong.
//! - [`Button`] debounces the button that starts and stops it.
//! - [`Line`] is a line of telemetry, sent a byte at a time so that printing never delays the loop.
//! - [`SimulatedMotor`] stands in for the bridge, the motor and the encoder on the host.
//!
//! # Examples
//!
//! ```
//! use motor_drive::{Drive, SETPOINT, SimulatedMotor};
//!
//! let mut motor = SimulatedMotor::new()?;
//! let mut drive = Drive::new()?;
//! drive.press_button(); // off until told to run
//! for _ in 0..1_000 {
//!     let duty = drive.step(motor.count());
//!     motor.step(duty);
//! }
//! assert!((motor.speed() - SETPOINT).abs() < 5.0);
//! # Ok::<(), regulate::ControlError>(())
//! ```

#![cfg_attr(not(test), no_std)]

use core::fmt;

use num_traits::ToPrimitive;
use regulate::pid::Pid;
use regulate::plants::DcMotor;
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::dc_motor::HOBBY_MOTOR_F32;
use regulate_examples::hold;

/// The control period $\Delta t$, in seconds: 1 kHz.
pub const TIME_STEP: f32 = 1e-3;
/// The supply voltage, in volts.
pub const SUPPLY_VOLTAGE: f32 = 12.0;
/// The speed the drive holds while it runs, in rad/s (about 2900 rpm).
pub const SETPOINT: f32 = 300.0;
/// Encoder counts per revolution: 512 lines, and four edges per line.
pub const COUNTS_PER_REVOLUTION: f32 = 2048.0;
/// Duty cycles run from 0 to this.
pub const FULL_DUTY: u16 = 1_000;
/// The closed-loop time constant the PI gains are designed for, in seconds.
const CLOSED_LOOP_TIME_CONSTANT: f32 = 0.02;
/// From this voltage up, the motor has to move the way it is pushed.
const FULL_PUSH: f32 = 0.95 * SUPPLY_VOLTAGE;
/// Periods at full push without moving that way before the drive gives up: 200 ms.
const STALL_PERIODS: u16 = 200;
/// Periods the button has to stay put to count as pressed or released: 20 ms.
const DEBOUNCE_PERIODS: u8 = 20;

/// The duty cycles of an H-bridge with one PWM input per direction, out of [`FULL_DUTY`].
///
/// At most one of them is above zero. Both at zero lets the motor coast.
///
/// # Examples
///
/// ```
/// use motor_drive::Duty;
///
/// assert_eq!(Duty::from_voltage(6.0), Duty { forward: 500, reverse: 0 });
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Duty {
    /// The duty cycle of the input that turns the motor forward.
    pub forward: u16,
    /// The duty cycle of the input that turns the motor in reverse.
    pub reverse: u16,
}

impl Duty {
    /// Both inputs low.
    pub const OFF: Self = Self { forward: 0, reverse: 0 };

    // --8<-- [start:duty]
    /// Converts a voltage to duty cycles, $d = \lvert V \rvert / V_s$ on the side of its sign.
    ///
    /// # Arguments
    ///
    /// * `voltage` - The voltage $V$ to put on the motor, in volts.
    ///
    /// # Returns
    ///
    /// The duty cycles. A voltage beyond the supply gives full duty, and a NaN gives none.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::Duty;
    ///
    /// assert_eq!(Duty::from_voltage(-24.0), Duty { forward: 0, reverse: 1_000 });
    /// assert_eq!(Duty::from_voltage(f32::NAN), Duty::OFF);
    /// ```
    #[must_use]
    pub fn from_voltage(voltage: f32) -> Self {
        let steps = |level: f32| {
            let fraction = (level / SUPPLY_VOLTAGE).clamp(0.0, 1.0);
            // Adding a half before truncating rounds to the nearest step.
            (fraction * f32::from(FULL_DUTY) + 0.5).to_u16().unwrap_or(0)
        };
        Self {
            forward: steps(voltage),
            reverse: steps(-voltage),
        }
    }
    // --8<-- [end:duty]

    /// Returns the mean voltage these duty cycles put on the motor.
    ///
    /// # Returns
    ///
    /// The voltage, in volts.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::Duty;
    ///
    /// assert_eq!(Duty { forward: 0, reverse: 250 }.voltage(), -3.0);
    /// ```
    #[must_use]
    pub fn voltage(self) -> f32 {
        (f32::from(self.forward) - f32::from(self.reverse)) / f32::from(FULL_DUTY) * SUPPLY_VOLTAGE
    }
}

/// Why the drive switched the motor off.
///
/// # Examples
///
/// ```
/// use motor_drive::Fault;
///
/// assert_eq!(Fault::Stalled.to_string(), "not moving at full voltage");
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// At full voltage the encoder did not count the way the motor was pushed.
    ///
    /// The shaft is blocked, or the encoder is unplugged or wired backwards.
    Stalled,
    /// The controller rejected its input.
    Control(ControlError),
}

impl fmt::Display for Fault {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Stalled => formatter.write_str("not moving at full voltage"),
            Self::Control(error) => write!(formatter, "controller: {error}"),
        }
    }
}

/// What the drive is doing.
///
/// # Examples
///
/// ```
/// use motor_drive::{Drive, Mode};
///
/// assert_eq!(Drive::new()?.mode(), Mode::Off);
/// # Ok::<(), regulate::ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// The motor is off, waiting for the button.
    Off,
    /// The loop is closed on [`SETPOINT`].
    Running,
    /// The motor is off because of a fault, until the button acknowledges it.
    Faulted(Fault),
}

/// The speed loop and its safeguards.
///
/// # Examples
///
/// The motor stays off until the button is pressed, whatever the encoder does:
///
/// ```
/// use motor_drive::{Drive, Duty};
///
/// let mut drive = Drive::new()?;
/// assert_eq!(drive.step(0), Duty::OFF);
/// assert_eq!(drive.step(40), Duty::OFF);
/// drive.press_button();
/// assert!(drive.step(40).forward > 0);
/// # Ok::<(), regulate::ControlError>(())
/// ```
#[derive(Debug, Clone)]
pub struct Drive {
    /// The PI speed loop, limited to the supply.
    controller: Pid<f32>,
    /// What the drive is doing.
    mode: Mode,
    /// The encoder count at the last step, or `None` before the first.
    last_count: Option<u16>,
    /// The last measured speed, in rad/s.
    speed: f32,
    /// The last commanded voltage, in volts.
    voltage: f32,
    /// How many periods the motor has been pushed fully without moving that way.
    stalled_for: u16,
}

impl Drive {
    /// Creates a drive that is off.
    ///
    /// # Returns
    ///
    /// The drive, with the PI design of the `dc_motor_speed` example.
    ///
    /// # Errors
    ///
    /// The errors of the design, if a motor parameter is out of range.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::Drive;
    ///
    /// assert_eq!(Drive::new()?.speed(), 0.0);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    pub fn new() -> Result<Self, ControlError> {
        let gains = HOBBY_MOTOR_F32.pi_gains(CLOSED_LOOP_TIME_CONSTANT)?;
        Ok(Self {
            controller: Pid::new(gains, OutputLimits::symmetric(SUPPLY_VOLTAGE)?),
            mode: Mode::Off,
            last_count: None,
            speed: 0.0,
            voltage: 0.0,
            stalled_for: 0,
        })
    }

    /// Returns what the drive is doing.
    ///
    /// # Returns
    ///
    /// The [`Mode`].
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::{Drive, Mode};
    ///
    /// let mut drive = Drive::new()?;
    /// drive.press_button();
    /// assert_eq!(drive.mode(), Mode::Running);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    #[must_use]
    pub const fn mode(&self) -> Mode {
        self.mode
    }

    /// Returns the last measured speed.
    ///
    /// # Returns
    ///
    /// The speed $\omega$, in rad/s.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::Drive;
    ///
    /// let mut drive = Drive::new()?;
    /// drive.step(0);
    /// drive.step(2); // two counts in a millisecond
    /// assert!((drive.speed() - 6.136).abs() < 1e-3);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    #[must_use]
    pub const fn speed(&self) -> f32 {
        self.speed
    }

    /// Starts the motor, stops it, or acknowledges a fault.
    ///
    /// The integrator starts from zero each time.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::{Drive, Duty, Mode};
    ///
    /// let mut drive = Drive::new()?;
    /// drive.press_button();
    /// drive.press_button();
    /// assert_eq!(drive.mode(), Mode::Off);
    /// assert_eq!(drive.step(0), Duty::OFF);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    pub fn press_button(&mut self) {
        self.controller.reset();
        self.stalled_for = 0;
        self.mode = match self.mode {
            Mode::Off => Mode::Running,
            Mode::Running | Mode::Faulted(_) => Mode::Off,
        };
    }

    // --8<-- [start:step]
    /// Runs one control period: measure the speed, update the controller, check for faults.
    ///
    /// ```math
    /// \omega_k = \frac{2 \pi}{N} \cdot \frac{n_k - n_{k-1}}{\Delta t}
    /// ```
    ///
    /// # Arguments
    ///
    /// * `count` - The encoder's 16-bit count $n_k$, which wraps.
    ///
    /// # Returns
    ///
    /// The duty cycles to apply: [`Duty::OFF`] unless the drive is running.
    ///
    /// # Examples
    ///
    /// The count wraps every 32 revolutions, and the speed does not notice:
    ///
    /// ```
    /// use motor_drive::Drive;
    ///
    /// let mut drive = Drive::new()?;
    /// drive.step(65_535);
    /// drive.step(1);
    /// assert!((drive.speed() - 6.136).abs() < 1e-3);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    pub fn step(&mut self, count: u16) -> Duty {
        // The difference modulo 2¹⁶, read as signed, is the movement since the last period.
        let last_count = self.last_count.replace(count).unwrap_or(count);
        let movement = count.wrapping_sub(last_count).cast_signed();
        self.speed = f32::from(movement) * core::f32::consts::TAU / (COUNTS_PER_REVOLUTION * TIME_STEP);
        if self.mode != Mode::Running {
            self.voltage = 0.0;
            return Duty::OFF;
        }
        // Did the last voltage move the motor the way it pushed?
        let blocked = self.voltage.abs() >= FULL_PUSH && self.speed * self.voltage <= 0.0;
        self.stalled_for = if blocked { self.stalled_for.saturating_add(1) } else { 0 };
        if self.stalled_for >= STALL_PERIODS {
            return self.fail(Fault::Stalled);
        }
        match self.controller.update(&SETPOINT, &self.speed, TIME_STEP) {
            Ok(voltage) => {
                self.voltage = voltage;
                Duty::from_voltage(voltage)
            }
            Err(error) => self.fail(Fault::Control(error)),
        }
    }

    /// Switches the motor off and remembers why.
    const fn fail(&mut self, fault: Fault) -> Duty {
        self.mode = Mode::Faulted(fault);
        self.voltage = 0.0;
        Duty::OFF
    }
    // --8<-- [end:step]
}

/// The telemetry of one moment: `run 300 rad/s 6306 mV`.
///
/// The numbers are whole, because formatting an `f32` takes longer on the chip than the control
/// period leaves.
impl fmt::Display for Drive {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.mode {
            Mode::Off => formatter.write_str("off")?,
            Mode::Running => formatter.write_str("run")?,
            Mode::Faulted(fault) => return write!(formatter, "fault: {fault}"),
        }
        let speed = self.speed.to_i32().unwrap_or(0);
        let millivolts = (self.voltage * 1e3).to_i32().unwrap_or(0);
        write!(formatter, " {speed} rad/s {millivolts} mV")
    }
}

/// A button, debounced.
///
/// # Examples
///
/// ```
/// use motor_drive::Button;
///
/// let mut button = Button::default();
/// assert!(!button.pressed(true)); // it may only be bouncing
/// let presses = (0..100).filter(|_| button.pressed(true)).count();
/// assert_eq!(presses, 1); // held down, it counts once
/// ```
#[derive(Debug, Clone, Copy, Default)]
pub struct Button {
    /// The accepted state: whether the button is down.
    down: bool,
    /// How many periods in a row the raw reading has differed from it.
    differing_for: u8,
}

impl Button {
    /// Takes one reading, and returns whether the button has just gone down.
    ///
    /// # Arguments
    ///
    /// * `down` - The raw reading of the pin, true while the button is down.
    ///
    /// # Returns
    ///
    /// `true` once per press, after 20 equal readings in a row.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::Button;
    ///
    /// let mut button = Button::default();
    /// // A contact that keeps bouncing is never a press.
    /// assert!((0..100).all(|reading| !button.pressed(reading % 2 == 0)));
    /// ```
    pub const fn pressed(&mut self, down: bool) -> bool {
        if down == self.down {
            self.differing_for = 0;
            return false;
        }
        self.differing_for = self.differing_for.saturating_add(1);
        if self.differing_for < DEBOUNCE_PERIODS {
            return false;
        }
        self.down = down;
        self.differing_for = 0;
        down
    }
}

/// A line of text, written at once and sent one byte at a time.
///
/// At 115200 baud a byte takes 87 µs, so sending one per control period never waits for the port. A
/// whole line would take 3 ms, three periods.
///
/// # Examples
///
/// ```
/// use core::fmt::Write;
/// use motor_drive::Line;
///
/// let mut line = Line::default();
/// line.write_str("ok")?;
/// assert_eq!(line.next_byte(), Some(b'o'));
/// assert_eq!(line.next_byte(), Some(b'k'));
/// assert_eq!(line.next_byte(), None);
/// # Ok::<(), core::fmt::Error>(())
/// ```
#[derive(Debug, Clone, Copy)]
pub struct Line {
    /// The text.
    bytes: [u8; 64],
    /// How much of `bytes` is text.
    length: usize,
    /// How much of it has been sent.
    sent: usize,
}

impl Default for Line {
    fn default() -> Self {
        Self {
            bytes: [0; 64],
            length: 0,
            sent: 0,
        }
    }
}

impl Line {
    /// Takes the next byte to send.
    ///
    /// # Returns
    ///
    /// The byte, or `None` once the line has been sent.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::Line;
    ///
    /// assert_eq!(Line::default().next_byte(), None);
    /// ```
    pub fn next_byte(&mut self) -> Option<u8> {
        let byte = *self.bytes.get(..self.length)?.get(self.sent)?;
        self.sent = self.sent.saturating_add(1);
        Some(byte)
    }
}

impl fmt::Write for Line {
    /// Appends text, or fails without writing any of it if it does not fit.
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let end = self.length.saturating_add(text.len());
        let space = self.bytes.get_mut(self.length..end).ok_or(fmt::Error)?;
        space.copy_from_slice(text.as_bytes());
        self.length = end;
        Ok(())
    }
}

/// The bridge, the motor and its encoder, simulated.
///
/// # Examples
///
/// ```
/// use motor_drive::{Duty, SimulatedMotor};
///
/// let mut motor = SimulatedMotor::new()?;
/// for _ in 0..500 {
///     motor.step(Duty::from_voltage(6.0));
/// }
/// assert!(motor.speed() > 250.0);
/// # Ok::<(), regulate::ControlError>(())
/// ```
#[derive(Debug, Clone, Copy)]
pub struct SimulatedMotor {
    /// The motor's model.
    plant: DcMotor<f32>,
    /// Speed and current $[\omega, i]$.
    state: [f32; 2],
    /// The encoder's position in counts, from 0 to 65,536.
    position: f32,
    /// Whether the shaft is blocked.
    pub blocked: bool,
}

impl SimulatedMotor {
    /// Creates the motor of the examples, at rest.
    ///
    /// # Returns
    ///
    /// The motor, with its encoder at zero.
    ///
    /// # Errors
    ///
    /// The errors of the plant, if a motor parameter is out of range.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::SimulatedMotor;
    ///
    /// assert_eq!(SimulatedMotor::new()?.count(), 0);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    pub fn new() -> Result<Self, ControlError> {
        Ok(Self {
            plant: HOBBY_MOTOR_F32.plant()?,
            state: [0.0; 2],
            position: 0.0,
            blocked: false,
        })
    }

    /// Runs the motor for one control period.
    ///
    /// # Arguments
    ///
    /// * `duty` - The duty cycles of the bridge.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::{Duty, SimulatedMotor};
    ///
    /// let mut motor = SimulatedMotor::new()?;
    /// motor.step(Duty::from_voltage(-12.0));
    /// assert!(motor.speed() < 0.0);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    pub fn step(&mut self, duty: Duty) {
        if self.blocked {
            self.state = [0.0; 2];
            return;
        }
        self.state = hold(&self.plant, &self.state, duty.voltage(), TIME_STEP, 10);
        let turned = self.speed() * TIME_STEP / core::f32::consts::TAU * COUNTS_PER_REVOLUTION;
        // The 16-bit counter wraps.
        self.position += turned;
        if self.position < 0.0 {
            self.position += 65_536.0;
        } else if self.position >= 65_536.0 {
            self.position -= 65_536.0;
        }
    }

    /// Returns the encoder's count.
    ///
    /// # Returns
    ///
    /// The count, from 0 to 65,535, wrapping.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::{Duty, SimulatedMotor};
    ///
    /// let mut motor = SimulatedMotor::new()?;
    /// for _ in 0..50 {
    ///     motor.step(Duty::from_voltage(-12.0));
    /// }
    /// assert!(motor.count() > 60_000); // it counted down through zero
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    #[must_use]
    pub fn count(&self) -> u16 {
        self.position.to_u16().unwrap_or(0)
    }

    /// Returns the true speed.
    ///
    /// # Returns
    ///
    /// The speed $\omega$, in rad/s.
    ///
    /// # Examples
    ///
    /// ```
    /// use motor_drive::SimulatedMotor;
    ///
    /// assert_eq!(SimulatedMotor::new()?.speed(), 0.0);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    #[must_use]
    pub const fn speed(&self) -> f32 {
        let [speed, _] = self.state;
        speed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Runs the drive on the motor, and returns the period in which it left `Running`, if it did.
    fn run(drive: &mut Drive, motor: &mut SimulatedMotor, periods: u16) -> Option<u16> {
        (0..periods).find(|_| {
            let duty = drive.step(motor.count());
            motor.step(duty);
            drive.mode() != Mode::Running
        })
    }

    #[test]
    fn the_drive_reaches_its_setpoint_and_stays() {
        let (mut drive, mut motor) = (Drive::new().unwrap(), SimulatedMotor::new().unwrap());
        drive.press_button();
        assert_eq!(run(&mut drive, &mut motor, 1_000), None);
        for _ in 0..2_000 {
            let duty = drive.step(motor.count());
            motor.step(duty);
            // The encoder resolves 3 rad/s per period, and the loop does not amplify that.
            assert!((motor.speed() - SETPOINT).abs() < 2.0, "speed {}", motor.speed());
        }
    }

    #[test]
    fn a_blocked_shaft_switches_the_motor_off() {
        let (mut drive, mut motor) = (Drive::new().unwrap(), SimulatedMotor::new().unwrap());
        motor.blocked = true;
        drive.press_button();
        let stopped = run(&mut drive, &mut motor, 1_000).unwrap();
        assert!((200..=210).contains(&stopped), "stopped after {stopped} ms");
        assert_eq!(drive.mode(), Mode::Faulted(Fault::Stalled));
        assert_eq!(drive.step(0), Duty::OFF);
        assert_eq!(drive.to_string(), "fault: not moving at full voltage");
    }

    #[test]
    fn an_encoder_wired_backwards_switches_the_motor_off() {
        let (mut drive, mut motor) = (Drive::new().unwrap(), SimulatedMotor::new().unwrap());
        drive.press_button();
        let stopped = (0..1_000).find(|_| {
            let duty = drive.step(0_u16.wrapping_sub(motor.count()));
            motor.step(duty);
            drive.mode() != Mode::Running
        });
        assert!(stopped.unwrap() < 210);
        assert_eq!(drive.mode(), Mode::Faulted(Fault::Stalled));
    }

    #[test]
    fn a_fault_has_to_be_acknowledged_before_a_restart() {
        let (mut drive, mut motor) = (Drive::new().unwrap(), SimulatedMotor::new().unwrap());
        motor.blocked = true;
        drive.press_button();
        run(&mut drive, &mut motor, 1_000);
        drive.press_button();
        assert_eq!(drive.mode(), Mode::Off);
        motor.blocked = false;
        drive.press_button();
        assert_eq!(run(&mut drive, &mut motor, 1_000), None);
        assert!((motor.speed() - SETPOINT).abs() < 5.0);
    }

    #[test]
    fn the_telemetry_fits_a_line_and_its_time() {
        use core::fmt::Write;
        let mut drive = Drive::new().unwrap();
        for mode in [
            Mode::Off,
            Mode::Running,
            Mode::Faulted(Fault::Control(ControlError::NonFinite)),
        ] {
            drive.mode = mode;
            (drive.speed, drive.voltage) = (-99_999.0, -12.0);
            let mut line = Line::default();
            writeln!(line, "{drive}").unwrap();
            let bytes = core::iter::from_fn(|| line.next_byte()).count();
            assert!(bytes < 100, "one byte per period has to finish before the next line");
        }
    }

    #[test]
    fn text_that_does_not_fit_is_refused_whole() {
        use core::fmt::Write;
        let mut line = Line::default();
        assert!(line.write_str(&"x".repeat(65)).is_err());
        assert_eq!(line.next_byte(), None);
    }
}
