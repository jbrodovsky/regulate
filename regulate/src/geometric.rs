//! Geometric control on SO(3) and SE(3) (tier 3, planned).
//!
//! Attitude and pose tracking defined on the manifold rather than in Euler angles or local
//! coordinates, so errors such as $e_R = \frac{1}{2}(R_d^\top R - R^\top R_d)^\vee$ are global
//! and singularity-free. Shares its Lie group conventions with `estimate`.
//!
//! Nothing is implemented yet.
