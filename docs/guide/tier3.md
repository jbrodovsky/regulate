# Tier 3: nonlinear control and allocation

Tier 3 covers plants that a single linear model does not describe well, and vehicles with more
actuators than controlled axes. Geometric SO(3)/SE(3) control is planned separately.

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

`nonlinear::Indi` (needs `std` or `libm`) commands an increment on the measured actuator
position $u_0$ from the measured acceleration $\dot{x}_0$:

$$
u = \operatorname{sat}\left(u_0 + G^{-1} (\nu - \dot{x}_0)\right)
$$

The unmodeled dynamics are already in $\dot{x}_0$, so only the control effectiveness $G$ needs
a model. The desired acceleration $\nu$ usually comes from an outer linear loop. Filter
$\dot{x}_0$ and $u_0$ with the same filter, or the increment is biased.

## Control allocation

The `allocation` module (needs `std` or `libm`) maps a virtual command $\nu$ (forces and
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
