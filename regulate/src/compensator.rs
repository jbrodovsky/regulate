//! Classical compensators (tier 2, planned): lead-lag and notch filters.
//!
//! Discretized from their continuous transfer functions (Tustin, with optional frequency
//! prewarping), for example the lead-lag $C(s) = k \frac{s/\omega_z + 1}{s/\omega_p + 1}$ and
//! the notch that removes a structural mode at $\omega_n$.
//!
//! Nothing is implemented yet.
