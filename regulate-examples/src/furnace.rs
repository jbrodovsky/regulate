//! An electric furnace that loses heat by convection and radiation, for the furnace example.
//!
//! # Examples
//!
//! ```
//! use regulate_examples::furnace::Furnace;
//!
//! // Holding 1000 °C takes far more than twice the power of 500 °C, because of the radiation.
//! assert!(Furnace::KILN.heat_loss(1000.0) > 3.0 * Furnace::KILN.heat_loss(500.0));
//! ```

use regulate::plants::Plant;

/// The Stefan-Boltzmann constant $\sigma$, in W/(m²·K⁴).
const STEFAN_BOLTZMANN: f64 = 5.670_374_419e-8;
/// 0 °C on the absolute scale, in K.
const ZERO_CELSIUS: f64 = 273.15;

/// A furnace chamber with an electric heater and a thermocouple in a sheath.
///
/// The state is $x = [T, T_m]$: the chamber's temperature and the thermocouple's, in °C. The input
/// is the heater's power $P$, in W:
///
/// ```math
/// C \dot{T} = P - q(T), \qquad \tau_m \dot{T}_m = T - T_m, \qquad
/// q(T) = h (T - T_a) + \sigma \varepsilon A \left( T_K^4 - T_{a,K}^4 \right)
/// ```
///
/// with $T_K$ the absolute temperature. A cold furnace loses little heat and is a slow
/// integrator. A hot one radiates strongly and is ten times faster.
///
/// # Examples
///
/// ```
/// use regulate::plants::Plant;
/// use regulate_examples::furnace::Furnace;
///
/// let kiln = Furnace::KILN;
/// // The power that balances the losses holds the temperature.
/// let [rate, _] = kiln.derivative(&[800.0, 800.0], &kiln.heat_loss(800.0));
/// assert!(rate.abs() < 1e-12);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Furnace {
    /// The heat capacity $C$, in J/K.
    pub heat_capacity: f64,
    /// The convective loss $h$, in W/K.
    pub convection: f64,
    /// The radiating area times its emissivity $\varepsilon A$, in m².
    pub radiating_area: f64,
    /// The ambient temperature $T_a$, in °C.
    pub ambient: f64,
    /// The thermocouple's time constant $\tau_m$, in seconds.
    pub sensor_lag: f64,
}

impl Furnace {
    /// A small kiln: 8 kJ/K, and about 4 kW of losses at 1000 °C.
    pub const KILN: Self = Self {
        heat_capacity: 8_000.0,
        convection: 1.0,
        radiating_area: 0.02,
        ambient: 20.0,
        sensor_lag: 10.0,
    };

    // --8<-- [start:loss]
    /// Returns the heat lost at a temperature.
    ///
    /// ```math
    /// q(T) = h (T - T_a) + \sigma \varepsilon A \left( T_K^4 - T_{a,K}^4 \right)
    /// ```
    ///
    /// # Arguments
    ///
    /// * `temperature` - The chamber's temperature $T$, in °C.
    ///
    /// # Returns
    ///
    /// The loss $q(T)$, in W, which is the power that holds $T$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::furnace::Furnace;
    ///
    /// assert!(Furnace::KILN.heat_loss(20.0).abs() < 1e-9);
    /// ```
    #[must_use]
    pub fn heat_loss(&self, temperature: f64) -> f64 {
        let radiated = |celsius: f64| STEFAN_BOLTZMANN * self.radiating_area * (celsius + ZERO_CELSIUS).powi(4);
        self.convection * (temperature - self.ambient) + radiated(temperature) - radiated(self.ambient)
    }

    /// Returns how fast the loss grows with temperature, the stiffness of the linearized plant.
    ///
    /// ```math
    /// q'(T) = h + 4 \sigma \varepsilon A T_K^3
    /// ```
    ///
    /// # Arguments
    ///
    /// * `temperature` - The chamber's temperature $T$, in °C.
    ///
    /// # Returns
    ///
    /// The slope $q'(T)$, in W/K. The linearized time constant is $C / q'(T)$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::furnace::Furnace;
    ///
    /// let kiln = Furnace::KILN;
    /// let difference = (kiln.heat_loss(800.1) - kiln.heat_loss(799.9)) / 0.2;
    /// assert!((kiln.loss_slope(800.0) - difference).abs() < 1e-5);
    /// ```
    #[must_use]
    pub fn loss_slope(&self, temperature: f64) -> f64 {
        self.convection + 4.0 * STEFAN_BOLTZMANN * self.radiating_area * (temperature + ZERO_CELSIUS).powi(3)
    }
    // --8<-- [end:loss]
}

impl Plant<f64> for Furnace {
    type State = [f64; 2];
    type Input = f64;
    type Output = f64;

    fn derivative(&self, state: &[f64; 2], power: &f64) -> [f64; 2] {
        let [temperature, measured] = *state;
        [
            (power - self.heat_loss(temperature)) / self.heat_capacity,
            (temperature - measured) / self.sensor_lag,
        ]
    }

    fn output(&self, state: &[f64; 2]) -> f64 {
        let [_, measured] = *state;
        measured
    }
}
