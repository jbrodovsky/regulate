//! Runs a closed loop, records it, measures it and checks the result.
//!
//! Every example uses the same few pieces, so its own file is about the controller:
//!
//! - [`simulate`] closes a loop around any single-input, single-output [`Plant`]
//! - [`Response`] is what it records: time, output and command, with step-response metrics
//! - [`check`] turns a bound into an error, so CI fails when a result leaves it
//! - [`Options`] reads `--figure` from the command line
//!
//! # Examples
//!
//! ```
//! use regulate::ControlError;
//! use regulate::plants::FirstOrderLag;
//! use regulate_examples::harness::simulate;
//!
//! // Open loop: a unit input on a lag with DC gain 2.
//! let response = simulate(&FirstOrderLag::new(2.0, 0.1)?, [0.0], 0.01, 200, |_, _| Ok(1.0))?;
//! assert!(response.metrics(2.0)?.steady_state_error.abs() < 1e-6);
//! # Ok::<(), ControlError>(())
//! ```

use std::error::Error;
use std::path::PathBuf;

use regulate::ControlError;
use regulate::metrics::{StepConfig, StepMetrics, step_metrics};
use regulate::plants::Plant;

use crate::figure::Figure;
use crate::hold;

/// RK4 sub-steps of the plant per control period.
const PLANT_SUBSTEPS: u16 = 10;

/// What an example was asked to do on the command line.
///
/// # Examples
///
/// ```
/// use regulate_examples::harness::Options;
///
/// let options = Options::parse(["--figure".to_owned()])?;
/// assert!(options.figure);
/// assert!(Options::parse(["--plot".to_owned()]).is_err());
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Options {
    /// Whether to redraw the example's figures under `docs/examples/figures`.
    pub figure: bool,
}

impl Options {
    /// Reads the options from the process's command line.
    ///
    /// # Returns
    ///
    /// The options.
    ///
    /// # Errors
    ///
    /// A usage message, if an argument is not known.
    ///
    /// # Examples
    ///
    /// ```no_run
    /// use regulate_examples::harness::Options;
    ///
    /// let options = Options::from_env()?;
    /// assert!(!options.figure);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn from_env() -> Result<Self, Box<dyn Error>> {
        Self::parse(std::env::args().skip(1))
    }

    /// Reads the options from a list of arguments.
    ///
    /// # Arguments
    ///
    /// * `arguments` - The arguments, without the program name.
    ///
    /// # Returns
    ///
    /// The options.
    ///
    /// # Errors
    ///
    /// A usage message, if an argument is not known.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::harness::Options;
    ///
    /// assert_eq!(Options::parse([])?, Options::default());
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn parse(arguments: impl IntoIterator<Item = String>) -> Result<Self, Box<dyn Error>> {
        let mut options = Self::default();
        for argument in arguments {
            match argument.as_str() {
                "--figure" => options.figure = true,
                _ => return Err(format!("unknown argument `{argument}`; usage: [--figure]").into()),
            }
        }
        Ok(options)
    }

    /// Saves a figure, if figures were asked for.
    ///
    /// # Arguments
    ///
    /// * `name` - The file name, without `.svg`.
    /// * `figure` - The figure to draw.
    ///
    /// # Returns
    ///
    /// The path written, or `None` without `--figure`.
    ///
    /// # Errors
    ///
    /// The errors of [`Figure::save`].
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::figure::Figure;
    /// use regulate_examples::harness::Options;
    ///
    /// let figure = Figure::new("time (s)", "position (m)");
    /// assert_eq!(Options::default().save("nothing", &figure)?, None);
    /// # Ok::<(), std::io::Error>(())
    /// ```
    pub fn save(&self, name: &str, figure: &Figure) -> std::io::Result<Option<PathBuf>> {
        if !self.figure {
            return Ok(None);
        }
        let path = figure.save(name)?;
        println!("wrote {}", path.display());
        Ok(Some(path))
    }
}

/// The sampled response of one closed-loop run.
///
/// # Examples
///
/// ```
/// use regulate_examples::harness::Response;
///
/// let mut response = Response::default();
/// response.record(0.0, 0.0, 1.0);
/// response.record(0.1, 0.5, 0.8);
/// assert_eq!(response.final_output(), Some(0.5));
/// ```
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Response {
    /// Sample times $t_k$, in seconds.
    pub times: Vec<f64>,
    /// Plant outputs $y_k$.
    pub outputs: Vec<f64>,
    /// Commands $u_k$ applied to the plant.
    pub commands: Vec<f64>,
}

impl Response {
    /// Appends one sample.
    ///
    /// # Arguments
    ///
    /// * `time` - The time $t_k$, in seconds.
    /// * `output` - The output $y_k$.
    /// * `command` - The command $u_k$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::harness::Response;
    ///
    /// let mut response = Response::default();
    /// response.record(0.0, 0.0, 1.0);
    /// assert_eq!(response.commands, [1.0]);
    /// ```
    pub fn record(&mut self, time: f64, output: f64, command: f64) {
        self.times.push(time);
        self.outputs.push(output);
        self.commands.push(command);
    }

    /// Returns the output over time, for a figure.
    ///
    /// # Returns
    ///
    /// The points $(t_k, y_k)$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::harness::Response;
    ///
    /// let mut response = Response::default();
    /// response.record(0.0, 2.0, 1.0);
    /// assert_eq!(response.output_points().next(), Some((0.0, 2.0)));
    /// ```
    pub fn output_points(&self) -> impl Iterator<Item = (f64, f64)> {
        self.times.iter().copied().zip(self.outputs.iter().copied())
    }

    /// Returns the command over time, for a figure.
    ///
    /// # Returns
    ///
    /// The points $(t_k, u_k)$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::harness::Response;
    ///
    /// let mut response = Response::default();
    /// response.record(0.0, 2.0, 1.0);
    /// assert_eq!(response.command_points().next(), Some((0.0, 1.0)));
    /// ```
    pub fn command_points(&self) -> impl Iterator<Item = (f64, f64)> {
        self.times.iter().copied().zip(self.commands.iter().copied())
    }

    /// Returns the last output.
    ///
    /// # Returns
    ///
    /// The output at the end of the run, or `None` before the first sample.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::harness::Response;
    ///
    /// assert_eq!(Response::default().final_output(), None);
    /// ```
    pub fn final_output(&self) -> Option<f64> {
        self.outputs.last().copied()
    }

    /// Returns the largest command magnitude.
    ///
    /// # Returns
    ///
    /// $\max_k \lvert u_k \rvert$, or zero before the first sample.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::harness::Response;
    ///
    /// let mut response = Response::default();
    /// response.record(0.0, 0.0, -3.0);
    /// assert_eq!(response.peak_command(), 3.0);
    /// ```
    pub fn peak_command(&self) -> f64 {
        self.commands.iter().fold(0.0, |peak, command| peak.max(command.abs()))
    }

    /// Returns the largest distance of the output from a reference, from a given time on.
    ///
    /// # Arguments
    ///
    /// * `start` - The time from which to look, in seconds.
    /// * `reference` - The reference $r(t)$.
    ///
    /// # Returns
    ///
    /// $\max_{t_k \ge t_0} \lvert r(t_k) - y_k \rvert$, or zero if there are no such samples.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::harness::Response;
    ///
    /// let mut response = Response::default();
    /// response.record(0.0, 0.0, 0.0);
    /// response.record(1.0, 0.9, 0.0);
    /// assert!((response.worst_error(0.5, |_| 1.0) - 0.1).abs() < 1e-12);
    /// ```
    pub fn worst_error(&self, start: f64, reference: impl Fn(f64) -> f64) -> f64 {
        self.output_points()
            .filter(|&(time, _)| time >= start)
            .fold(0.0, |worst: f64, (time, output)| {
                worst.max((reference(time) - output).abs())
            })
    }

    /// Measures the whole run as a step response.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The setpoint $r$.
    ///
    /// # Returns
    ///
    /// Rise time, overshoot, settling time and steady-state error.
    ///
    /// # Errors
    ///
    /// The errors of [`step_metrics`]: too few samples, a non-finite one, or a response that does
    /// not move.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::harness::Response;
    /// # use regulate::ControlError;
    ///
    /// let mut response = Response::default();
    /// for (time, output) in [(0.0, 0.0), (1.0, 1.2), (2.0, 1.0)] {
    ///     response.record(time, output, 0.0);
    /// }
    /// assert!((response.metrics(1.0)?.overshoot - 0.2).abs() < 1e-12);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn metrics(&self, setpoint: f64) -> Result<StepMetrics<f64>, ControlError> {
        step_metrics(&self.times, &self.outputs, setpoint, &StepConfig::default())
    }

    /// Measures the run from `start` on as a step response, timed from `start`.
    ///
    /// # Arguments
    ///
    /// * `start` - The time of the step, in seconds.
    /// * `setpoint` - The setpoint $r$.
    ///
    /// # Returns
    ///
    /// Rise time, overshoot, settling time and steady-state error.
    ///
    /// # Errors
    ///
    /// The errors of [`step_metrics`].
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::harness::Response;
    /// # use regulate::ControlError;
    ///
    /// let mut response = Response::default();
    /// for (time, output) in [(0.0, 0.0), (1.0, 0.0), (2.0, 1.0), (3.0, 1.0)] {
    ///     response.record(time, output, 0.0);
    /// }
    /// assert_eq!(response.metrics_from(1.0, 1.0)?.settling_time, 1.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn metrics_from(&self, start: f64, setpoint: f64) -> Result<StepMetrics<f64>, ControlError> {
        let (times, outputs): (Vec<f64>, Vec<f64>) = self
            .output_points()
            .filter(|&(time, _)| time >= start)
            .map(|(time, output)| (time - start, output))
            .unzip();
        step_metrics(&times, &outputs, setpoint, &StepConfig::default())
    }
}

// --8<-- [start:simulate]
/// Closes a loop around a plant and records it.
///
/// Each period `control` gets the time and the plant's state and returns a command, which is held
/// while the plant integrates over the period:
///
/// ```math
/// u_k = \kappa(t_k, x_k), \qquad x_{k+1} = \operatorname{RK4}^{n}(x_k, u_k, \Delta t / n)
/// ```
///
/// # Arguments
///
/// * `plant` - The plant.
/// * `initial_state` - The state $x_0$.
/// * `time_step` - The control period $\Delta t$, in seconds.
/// * `steps` - The number of periods to simulate.
/// * `control` - The controller: time and state in, command out.
///
/// # Returns
///
/// The sampled response, with `steps + 1` samples.
///
/// # Errors
///
/// The first error that `control` returns.
///
/// # Examples
///
/// ```
/// use regulate::ControlError;
/// use regulate::plants::DoubleIntegrator;
/// use regulate_examples::harness::simulate;
///
/// // A PD law, critically damped.
/// let response = simulate(&DoubleIntegrator, [1.0, 0.0], 0.01, 1_000, |_, [position, velocity]| {
///     Ok(-position - 2.0 * velocity)
/// })?;
/// assert!(response.worst_error(9.0, |_| 0.0) < 2e-3);
/// # Ok::<(), ControlError>(())
/// ```
pub fn simulate<P: Plant<f64, Input = f64, Output = f64>>(
    plant: &P,
    initial_state: P::State,
    time_step: f64,
    steps: u32,
    mut control: impl FnMut(f64, P::State) -> Result<f64, ControlError>,
) -> Result<Response, ControlError> {
    let mut state = initial_state;
    let mut response = Response::default();
    for step in 0..=steps {
        let time = f64::from(step) * time_step;
        let command = control(time, state)?;
        response.record(time, plant.output(&state), command);
        state = hold(plant, &state, &command, time_step, PLANT_SUBSTEPS);
    }
    Ok(response)
}
// --8<-- [end:simulate]

/// Prints the header of a step-response table, for rows from [`print_metrics`].
///
/// # Examples
///
/// ```
/// regulate_examples::harness::print_metrics_header();
/// # assert!(true);
/// ```
pub fn print_metrics_header() {
    println!(
        "{:<34} {:>11} {:>10} {:>11} {:>13}",
        "", "rise time", "overshoot", "settling", "ss error"
    );
}

/// Prints one row of a step-response table.
///
/// # Arguments
///
/// * `label` - What was run.
/// * `metrics` - Its metrics.
///
/// # Examples
///
/// ```
/// use regulate::metrics::{StepConfig, step_metrics};
/// use regulate_examples::harness::print_metrics;
///
/// let metrics = step_metrics(&[0.0, 0.1, 0.2], &[0.0, 1.0, 1.0], 1.0, &StepConfig::default())?;
/// print_metrics("simulated", &metrics);
/// # assert!(metrics.rise_time > 0.0);
/// # Ok::<(), regulate::ControlError>(())
/// ```
pub fn print_metrics(label: &str, metrics: &StepMetrics<f64>) {
    print_metrics_row(
        label,
        metrics.rise_time,
        metrics.overshoot,
        metrics.settling_time,
        metrics.steady_state_error,
    );
}

/// Prints the row of a first-order lag's step response, which a design aims for.
///
/// It neither overshoots nor leaves an error.
///
/// # Arguments
///
/// * `label` - The design.
/// * `rise_time` - The lag's rise time, in seconds.
/// * `settling_time` - The lag's settling time, in seconds.
///
/// # Examples
///
/// ```
/// regulate_examples::harness::print_first_order_design("design", 0.1, 0.2);
/// # assert!(true);
/// ```
pub fn print_first_order_design(label: &str, rise_time: f64, settling_time: f64) {
    print_metrics_row(label, rise_time, 0.0, settling_time, 0.0);
}

/// Prints one row, with times in seconds and the overshoot as a fraction.
fn print_metrics_row(label: &str, rise_time: f64, overshoot: f64, settling_time: f64, steady_state_error: f64) {
    println!(
        "{label:<34} {:>8.1} ms {:>8.1} % {:>8.1} ms {steady_state_error:>13.4}",
        1e3 * rise_time,
        1e2 * overshoot,
        1e3 * settling_time,
    );
}

/// Fails the example unless a condition holds.
///
/// # Arguments
///
/// * `condition` - What should be true.
/// * `message` - What was expected, for the error.
///
/// # Returns
///
/// Nothing, if the condition holds.
///
/// # Errors
///
/// `message`, if it does not.
///
/// # Examples
///
/// ```
/// use regulate_examples::harness::check;
///
/// assert!(check(1.0 < 2.0, "one is less than two").is_ok());
/// assert!(check(1.0 > 2.0, "one is more than two").is_err());
/// ```
pub fn check(condition: bool, message: &str) -> Result<(), Box<dyn Error>> {
    if condition { Ok(()) } else { Err(message.into()) }
}
