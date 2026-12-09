//! PID control (tier 1, planned).
//!
//! A discrete PID controller in parallel form, with integrator anti-windup (clamping and
//! back-calculation), a first-order filter on the derivative term, derivative on measurement to
//! avoid setpoint kick, and output and rate limits:
//!
//! ```math
//! u_k = k_p e_k + k_i \sum_{j \le k} e_j \Delta t - k_d \dot{\tilde{y}}_k,
//! \qquad u_{\min} \le u_k \le u_{\max}
//! ```
//!
//! Here $e_k = r_k - y_k$ is the tracking error and $\tilde{y}$ the low-pass filtered measurement.
//!
//! Nothing is implemented yet.
