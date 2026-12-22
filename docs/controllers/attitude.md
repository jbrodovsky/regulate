# Attitude on SO(3)

Turns a rigid body to any attitude, without Euler angles and their singularities.

## Theory

A rigid body with inertia $J$ and body rate $\Omega$ turns under a torque $M$ as

$$
J \dot{\Omega} + \Omega \times J \Omega = M
$$

A rigid body's attitude lives on the rotation group SO(3), a curved three-dimensional space, not
a vector space. Every three-parameter description of it, such as Euler angles, is singular
somewhere (gimbal lock). Unit quaternions are global but cover SO(3) twice, since $q$ and $-q$
are the same attitude, so a controller acting on a quaternion error can unwind a full turn
instead of taking the short way, or chatter between the two.

Geometric control defines the error on SO(3) itself, through the attitude error function

$$
\Psi(R, R_d) = \tfrac{1}{2} \operatorname{tr}\left( I - R_d^\top R \right)
$$

which is zero only at $R = R_d$ and grows with the angle of the rotation between them. Its
gradient is the attitude error $e_R$ used by the law below. A Lyapunov function built from
$\Psi$ and the rotational kinetic energy shows exponential stability for attitude errors below
90° and exponential attractiveness below 180°. Global
stability is impossible: no continuous time-invariant feedback can globally stabilize an
attitude on SO(3) (Bhat and Bernstein, 2000), because of its topology. The best possible is
almost-global convergence, from every attitude except a set of measure zero, and that is what
this law achieves.

The law follows Lee, Leok and McClamroch (CDC 2010).

## In regulate

Conventions match `estimate`'s Lie groups, so an `estimate` attitude estimate is a valid
measurement with no conversion:

- An attitude is a nalgebra `UnitQuaternion` $R$ that maps body-frame vectors to the world frame.
- Angular velocity $\Omega$, torque $M$ and body forces are in the body frame.
- Positions, velocities and accelerations are in the world frame, in SI units.

[`geometric::AttitudeController`](https://docs.rs/regulate/latest/regulate/geometric/struct.AttitudeController.html) computes the body torque from an `AttitudeReference`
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

## Example

A body is released at rest at 45°, 120° and 179° from its reference, tilted about a skew axis
(`regulate-examples/examples/attitude.rs`). One design covers all three:

```rust
--8<-- "regulate-examples/examples/attitude.rs:design"
```

```rust
--8<-- "regulate-examples/examples/attitude.rs:loop"
```

![Angle to the reference and torque from three initial tilts](../examples/figures/attitude.svg)

It settles within 1° in 1.1 s, 1.6 s and 3.2 s. The run from 179° starts slowly, which is the
topology showing through: the error $e_R$ has magnitude $\sin\theta$, so it is nearly zero close to
upside down, and at exactly 180° it is zero. Any small disturbance gets a real body off that point. If the
delay matters, give the controller a reference that turns there gradually instead of a step.

```sh
cargo run -p regulate-examples --example attitude
```

**Worked example:** [quadrotor](../examples/quadrotor.md), the inner loop of a thrust-vectored
vehicle.
