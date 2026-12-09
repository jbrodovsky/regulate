//! Loop structures (tier 1, planned): cascaded loops, feedforward and gain scheduling.
//!
//! Cascades connect an outer controller's output to an inner controller's setpoint, with
//! limits passed down so the inner loop's saturation stops the outer integrator. Feedforward adds
//! a model-based term $u_{\text{ff}}(r, \dot{r})$ to any feedback law. Gain scheduling
//! interpolates controller parameters over a scheduling variable such as airspeed or altitude.
//!
//! Nothing is implemented yet.
