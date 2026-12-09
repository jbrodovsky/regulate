//! Model predictive control (tier 3, planned after v1).
//!
//! Linear MPC over a finite horizon, with the quadratic program solved behind a solver trait so
//! an embedded solver and a desktop solver are interchangeable:
//!
//! ```math
//! \min_{u_{0:N-1}} \sum_{k=0}^{N-1} \left( x_k^\top Q x_k + u_k^\top R u_k \right) + x_N^\top P x_N
//! \quad \text{s.t.} \quad x_{k+1} = A x_k + B u_k,\ u_k \in \mathcal{U},\ x_k \in \mathcal{X}
//! ```
//!
//! Nothing is implemented yet; MPC comes after v1.
