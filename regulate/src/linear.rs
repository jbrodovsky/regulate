//! Linear state-space control (tier 2, planned): discrete LQR and LQI, LQG and pole placement.
//!
//! The discrete LQR gain $K$ minimizes $\sum_k x_k^\top Q x_k + u_k^\top R u_k$ subject to
//! $x_{k+1} = A x_k + B u_k$, from the discrete algebraic Riccati equation:
//!
//! ```math
//! P = A^\top P A - A^\top P B (R + B^\top P B)^{-1} B^\top P A + Q,
//! \qquad K = (R + B^\top P B)^{-1} B^\top P A
//! ```
//!
//! LQI augments the state with the integral of the tracking error. LQG closes the loop on the
//! estimate from an `estimate` Kalman filter, keeping the separation principle visible in the
//! types. Pole placement assigns closed-loop eigenvalues directly.
//!
//! Nothing is implemented yet.
