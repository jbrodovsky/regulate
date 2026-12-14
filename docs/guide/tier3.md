# Tier 3: advanced control

Tier 3 covers rigid bodies whose attitude a linear model cannot describe globally, plants that a
single linear model does not describe well, and vehicles with more actuators than controlled
axes. Everything here except `SlidingMode` needs the `std` or `libm` feature, for nalgebra's
`RealField`.

## Geometric control

The `geometric` module tracks attitude on SO(3) and pose on SE(3) directly, rather than in Euler
angles or another local chart, so the error is defined everywhere and has no singularity. The laws
follow Lee, Leok and McClamroch (CDC 2010) for a rigid body with inertia $J$,
$J \dot{\Omega} + \Omega \times J \Omega = M$.

Conventions match `estimate`'s Lie groups, so an `estimate` attitude estimate is a valid
measurement with no conversion:

- An attitude is a nalgebra `UnitQuaternion` $R$ that maps body-frame vectors to the world frame.
- Angular velocity $\Omega$, torque $M$ and body forces are in the body frame.
- Positions, velocities and accelerations are in the world frame, in SI units.

`geometric::AttitudeController` computes the body torque from an `AttitudeReference`
$(R_d, \Omega_d, \dot{\Omega}_d)$ and a measured `AttitudeState` $(R, \Omega)$:

$$
\begin{aligned}
e_R &= \tfrac{1}{2} \left( R_d^\top R - R^\top R_d \right)^\vee, \qquad
e_\Omega = \Omega - R^\top R_d \Omega_d \\
M &= \operatorname{sat}\left( -k_R e_R - k_\Omega e_\Omega + \Omega \times J \Omega
  - J \left( \hat{\Omega} R^\top R_d \Omega_d - R^\top R_d \dot{\Omega}_d \right) \right)
\end{aligned}
$$

- **The error.** $e_R$ is smooth everywhere and equals $\operatorname{Log}(R_d^\top R)$ to first
  order. Unsaturated, the loop converges from every error below a half turn and from almost
  every attitude: only an error of exactly $\pi$ does not converge.
- **Gains.** `AttitudeGains { attitude, rate }` are $k_R$ and $k_\Omega$; any positive pair is
  stable. For a principal inertia $J_i$, $k_R \approx J_i \omega_n^2$ and
  $k_\Omega \approx 2 \zeta J_i \omega_n$ set the small-angle natural frequency and damping
  about that axis.
- **Feedforward.** The gyroscopic term $\Omega \times J \Omega$ and the reference rate and
  acceleration terms are feedforward; `AttitudeReference::constant(R_d)` holds an attitude.
- **Limits.** The torque is saturated per body axis.

`geometric::PoseController` adds a translational loop for a fully actuated body of mass $m$
(thrusters, underwater vehicles, manipulator end effectors) and returns a body-frame `Wrench`:

$$
f = \operatorname{sat}\left( R^\top \left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right) \right),
\qquad e_x = x - x_d, \quad e_v = v - \dot{x}_d
$$

The force cancels gravity $g$ and feeds the reference acceleration forward, so each axis of the
position error obeys $m \ddot{e}_x + k_v \dot{e}_x + k_x e_x = 0$ whatever the attitude:
`PositionGains` $k_x = m \omega_n^2$, $k_v = 2 \zeta m \omega_n$ place it exactly. The torque comes
from the attitude controller it wraps.

A multirotor can only thrust along one body axis, so its reference attitude has to be built from
the desired force (Lee's underactuated law). That is not implemented yet; it is an open item in
the [design decisions](../design.md). Both controllers are static laws, so they keep no state and
`reset` does nothing.

## Sliding mode control

`nonlinear::SlidingMode` drives the sliding variable $s = \dot{e} + \lambda e$ (with
$e = r - y$) to zero, after which the error decays as $e^{-\lambda t}$ regardless of bounded
model error:

$$
u = \operatorname{sat}_{\text{out}}\left(u_{\text{eq}} + k \operatorname{sat}(s / \phi)\right)
$$

- $\lambda$ (`surface_slope`) sets the closed-loop speed on the surface.
- $k$ (`switching_gain`) must exceed the bound on what the model misses.
- $\phi$ (`boundary_layer`) replaces the discontinuous sign function with a linear band, which
  removes chattering at the cost of a small error band $|s| \le \phi$.
- $u_{\text{eq}}$ is an optional model-based term (`update_with_equivalent`); without it the
  switching term does all the work.

Setpoint and measurement are `nonlinear::PhaseState { value, rate }`: the rate is measured or
estimated by the caller, not differentiated inside.

## INDI

`nonlinear::Indi` commands an increment on the measured actuator
position $u_0$ from the measured acceleration $\dot{x}_0$:

$$
u = \operatorname{sat}\left(u_0 + G^{-1} (\nu - \dot{x}_0)\right)
$$

The unmodeled dynamics are already in $\dot{x}_0$, so only the control effectiveness $G$ needs
a model. The desired acceleration $\nu$ usually comes from an outer linear loop. Filter
$\dot{x}_0$ and $u_0$ with the same filter, or the increment is biased.

## Control allocation

The `allocation` module maps a virtual command $\nu$ (forces and
moments) to $M$ actuators through the effectiveness $B$, with $B u = \nu$ and per-actuator
limits:

| Function | Handles limits | Cost | When $\nu$ is unattainable |
|---|---|---|---|
| `pseudo_inverse` | no | lowest | n/a |
| `redistributed_pseudo_inverse` | clamps and re-solves | low | clamped best effort |
| `weighted_least_squares` | exactly (active set) | highest | trades axes by $W_\nu$ |

Weighted least squares solves

$$
\min_{u_{\min} \le u \le u_{\max}} \lVert W_u (u - u_p) \rVert^2 + \gamma \lVert W_\nu (B u - \nu) \rVert^2
$$

with a large $\gamma$ so meeting $\nu$ dominates, and $u_p$ a preferred (trim) command. See
[benchmarks](../benchmarks.md) for what each costs per step.
