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

`geometric::TranslationController` is that translational law on its own. From a
`TranslationReference` $(x_d, \dot{x}_d, \ddot{x}_d)$ and a measured `TranslationState` $(x, v)$
it returns the world-frame force, saturated per world axis:

$$
F = \operatorname{sat}\left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right)
$$

`PoseController` computes its force with the same law before rotating it into the body frame.
The three controllers are static laws, so they keep no state and `reset` does nothing.

`geometric::PointingFrame` builds an `AttitudeReference` that points one body axis $a$ along a
world-frame vector $v$, and turns a second body axis $c$, perpendicular to $a$, as close as it can
to a heading $h$. It is built once from the two axes, `PointingFrame::new(a, c)`, and each call to
`reference` takes $v$ and $h$ as `VectorDerivatives`: a value with its first two time
derivatives. With the pointing axis along $e_3$ and the heading axis along $e_1$:

$$
b_3 = \frac{v}{\lVert v \rVert}, \quad
b_2 = \frac{b_3 \times h}{\lVert b_3 \times h \rVert}, \quad
b_1 = b_2 \times b_3, \qquad
R_c = \begin{bmatrix} b_1 & b_2 & b_3 \end{bmatrix}
$$

and the mounting $M = [c,\ a \times c,\ a]$ carries that onto the chosen axes: $R_d = R_c M^\top$,
so $R_d a = b_3$ and $R_d c = b_1$. The body rate $\Omega_d$ and acceleration $\dot{\Omega}_d$
are differentiated exactly from $\dot{v}$, $\ddot{v}$, $\dot{h}$ and $\ddot{h}$ through the
normalizations and cross products. The choice of axes is where a frame convention comes in:
$a = +z$ for a multirotor in a $z$-up body frame, $a = -z$ in a forward-right-down one. A zero
$v$, or a heading parallel to $v$, defines no frame and returns `InvalidParameter`. Besides thrust
vectoring, it points an antenna or a camera boresight at a target.

### Composing thrust-vectored control

A body that pushes along one axis, such as a multirotor or a gimballed rocket, has no controller
type of its own. Each period, three blocks are wired together:

1. `TranslationController` gives the force $f_d$ that would drive a point mass along the
   reference.
2. `PointingFrame` points the thrust axis along $f_d$ and builds $(R_d, \Omega_d, \dot{\Omega}_d)$
   from $f_d$, its derivatives and a heading.
3. `AttitudeController` tracks that reference, and the thrust is the force along the body's
   thrust axis, $f = \operatorname{clamp}(f_d \cdot R a, 0, f_{\max})$.

The [quadrotor example](../examples.md#quadrotor-thrust-vectoring-from-generic-blocks) does this
on a circle:

```rust
--8<-- "regulate/examples/quadrotor_circle.rs:loop"
```

`PointingFrame` differentiates exactly what it is given, so where the derivatives of $f_d$ come
from is the caller's choice. The example takes them from the reference alone (differential
flatness): $\dot{f}_d = m x_d^{(3)}$ and $\ddot{f}_d = m x_d^{(4)}$. That is exact feedforward on
the reference. Off it, the dropped feedback part of $\dot{f}_d$ and $\ddot{f}_d$ makes $\Omega_d$
and $\dot{\Omega}_d$ wrong by a term proportional to the tracking errors, which puts the closed
loop outside the hypotheses of Lee's theorem (exponential stability for an attitude error below
90°, almost-global exponential attractiveness below 180°; not almost-global stability). It
converges in practice when the attitude loop is much faster than the translational loop: ten
times faster in the example. Zero jerk and snap reduce it to the quasi-static case.

"Exact on the reference" has one precondition: the translational limits must not clip the
reference force $m(\ddot{x}_d - g)$, or the force no longer matches the derivatives passed in.
Choose limits above it everywhere on the path.

Keep the commanded force away from zero. The thrust direction is $f_d / \lVert f_d \rVert$, so
$\Omega_d$ and $\dot{\Omega}_d$ grow as $1 / \lVert f_d \rVert$: a force near zero (a command to
fall, or to descend faster than gravity) asks for huge rates, and an exactly zero force returns
`InvalidParameter`. Lee's law assumes the same. A positive lower limit on the translational
loop's up axis keeps $f_d$ away from zero and above the horizon: with $z$ up,
`OutputLimits::new(f_min, f_max)` as the third limit, with $f_{\min}$ below the reference
force's upward component everywhere on the path, so that it never clips the reference. The
example uses 3 N against the 14.7 N its level circle needs. The heading has a singularity of the
same kind: the rates grow as $1 / \sin\theta$, with $\theta$ the angle between the heading and
the force, and a heading within $\sqrt{\epsilon}$ of parallel returns `InvalidParameter`. A
horizontal heading stays well away from the thrust direction while the tilt stays well below
90°. In a flight loop, hold the last good reference for a period that returns an error, rather
than stopping the loop.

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
