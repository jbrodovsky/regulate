# Quadrotor

A quadrotor flies onto a circle from rest, tilted and out of place.

regulate has no multirotor controller. A body that can push only along one axis is wired from
three generic blocks of the `geometric` module, after Lee, Leok and McClamroch's control on
SE(3). ## The vehicle

The plant is a rigid body of mass $m = 1.5$ kg and inertia
$J = \operatorname{diag}(0.02, 0.02, 0.04)$ kg·m², in a $z$-up world, with the thrust $f$ along
body $+z$:

$$
m \ddot{x} = f R e_3 + m g, \qquad
J \dot{\Omega} + \Omega \times J \Omega = M, \qquad
\dot{R} = R \hat{\Omega}
$$

## Design

Each period, at 1 kHz:

1. A [`TranslationController`](https://docs.rs/regulate/latest/regulate/geometric/struct.TranslationController.html)
   gives the world-frame force that drives a point mass along the reference,
   $f_d = \operatorname{sat}\left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right)$.
2. A [`PointingFrame`](https://docs.rs/regulate/latest/regulate/geometric/struct.PointingFrame.html)
   builds the attitude reference $R_d$ that points body $+z$ along $f_d$, with body $+x$ toward
   world $+x$, and its body rate $\Omega_d$ and acceleration $\dot{\Omega}_d$ from the
   derivatives of $f_d$.
3. An [`AttitudeController`](https://docs.rs/regulate/latest/regulate/geometric/struct.AttitudeController.html)
   tracks $R_d$, and the thrust is the force along the body's thrust axis,
   $f = \operatorname{clamp}(f_d \cdot R e_3, 0, f_{\max})$.

```rust
--8<-- "regulate-examples/examples/quadrotor_circle.rs:loop"
```

The derivatives of $f_d$ come from the reference alone (differential flatness):
$\dot{f}_d = m x_d^{(3)}$ and $\ddot{f}_d = m x_d^{(4)}$. That is exact on the reference. Off it,
they miss the derivative of the feedback term, and the loop still converges because the attitude
loop is ten times faster than the translational one; 
[Composing thrust-vectored control](../controllers/pointing.md#composing-thrust-vectored-control) says what
that does and does not guarantee. The force limits, ±40 N per axis, sit above the reference force
$m(\ddot{x}_d - g)$, at most 15 N on the circle, so they never clip it there and the feedforward
stays exact. The up axis is also held to at least 3 N, which keeps $f_d$ away from zero, where
the pointing reference's rates blow up; the circle needs 14.7 N, so that limit never clips the
reference either.

The translational gains place each axis at $\omega_n = 2$ rad/s, $\zeta = 1$:
$k_x = m \omega_n^2 = 6$ N/m and $k_v = 2 \zeta m \omega_n = 6$ N·s/m. The attitude gains place
the heaviest axis at $\omega_n = 20$ rad/s, $\zeta = 0.8$: $k_R = J \omega_n^2 = 16$ N·m and
$k_\Omega = 2 \zeta J \omega_n = 1.28$ N·m·s. The lighter axes come out faster and better damped.

## Results

The quadrotor starts at rest at the origin, tilted 0.6 rad about $x$, 3.6 m from the start of a
circle of radius 2 m at 3 m altitude, flown at 1 rad/s:

| Time | Position error | Attitude error | Thrust |
|-----:|---------------:|---------------:|-------:|
|  0 s |        3.606 m |      0.982 rad | 20.2 N |
|  1 s |        1.623 m |      0.028 rad | 13.2 N |
|  2 s |        0.376 m |      0.007 rad | 14.0 N |
|  4 s |       15.2 mm  |      0.2 mrad  | 15.0 N |
|  6 s |        0.4 mm  |    15 µrad     | 15.0 N |
| 10 s |        0.2 mm  |     2 µrad     | 15.0 N |

![The path over the ground, from rest onto the circle](figures/quadrotor_path.svg)

![Position error, attitude error and thrust over the first six seconds](figures/quadrotor_errors.svg)

Over the last 10 s the worst errors are 0.20 mm and 1.7 µrad, against bounds of 1 mm and
1 mrad. What remains of the position error is the zero-order hold: the force is held for a
millisecond while the reference acceleration turns at 1 rad/s. The plant's translation is
integrated exactly for the held acceleration; semi-implicit Euler would leave its velocity half a
step behind, which the velocity feedback turns into a further 0.6 mm of offset that belongs to
the simulation, not to the controller.

## Where it breaks

- **Near free fall.** The thrust direction is undefined at zero force, so a path that descends close
  to 1 g asks for unbounded rates. Keep the lower limit on the up axis.
- **When the limits clip the reference.** The derivatives passed to the pointing frame then no longer
  match the force. Slow the path down instead.
- **Without a state estimate.** The example measures position, velocity, attitude and rate
  perfectly. An estimator such as [`estimate`](https://jbrodovsky.github.io/estimate/) uses the same
  attitude convention, so its output can be passed straight in.

```sh
cargo run -p regulate-examples --example quadrotor_circle
```
