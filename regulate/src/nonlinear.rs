//! Nonlinear and robust control (tier 3, planned): sliding mode control and INDI.
//!
//! Sliding mode control drives a sliding surface $s(x) = 0$ in finite time with a boundary layer
//! to limit chattering. Incremental nonlinear dynamic inversion (INDI) commands an increment
//! $\Delta u = G^{-1}(\nu - \dot{x}_0)$ from measured acceleration, which makes it robust to
//! model error.
//!
//! Nothing is implemented yet.
