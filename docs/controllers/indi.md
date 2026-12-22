# INDI

Cancels a plant's nonlinear dynamics by measuring them instead of modelling them.

## Theory

Nonlinear dynamic inversion (NDI, or feedback linearization) cancels the dynamics of a plant
$\dot{x} = f(x) + G(x) u$ with $u = G^{-1} (\nu - f(x))$, which leaves $\dot{x} = \nu$ for a
linear outer loop to command. It needs an accurate model of $f$, which is often the hardest part
to get (aerodynamics, for example).

Incremental NDI expands the dynamics to first order about the current sample
$(x_0, u_0)$:

$$
\dot{x} \approx \dot{x}_0 + G(x_0) (u - u_0)
$$

The change in $f$ over one short sample is neglected next to the change produced by the
actuators, which holds when the actuators and the sample rate are fast compared with the
dynamics. Setting $\dot{x} = \nu$ gives the law below. The measured acceleration $\dot{x}_0$
replaces the model of $f$, so the controller is robust to model error in $f$, but it depends on a
good acceleration measurement, and on $\dot{x}_0$ and $u_0$ being synchronized (Sieberling, Chu
and Mulder, 2010; Smeur, Chu and de Croon, 2016).

## In regulate

[`nonlinear::Indi`](https://docs.rs/regulate/latest/regulate/nonlinear/struct.Indi.html) commands an increment on the measured actuator
position $u_0$ from the measured acceleration $\dot{x}_0$:

$$
u = \operatorname{sat}\left(u_0 + G^{-1} (\nu - \dot{x}_0)\right)
$$

The unmodeled dynamics are already in $\dot{x}_0$, so only the control effectiveness $G$ needs
a model. The desired acceleration $\nu$ usually comes from an outer linear loop. Filter
$\dot{x}_0$ and $u_0$ with the same filter, or the increment is biased.

## Example

An underwater vehicle turns against quadratic drag, $\dot{r} = -c r |r| + g u$
(`regulate-examples/examples/indi.rs`). The model has half the real drag. Plain inversion uses it:

```rust
--8<-- "regulate-examples/examples/indi.rs:inversion"
```

INDI uses only the effectiveness $g$, and the measured angular acceleration:

```rust
--8<-- "regulate-examples/examples/indi.rs:indi"
```

![Yaw rate and torque under plain inversion with a wrong model, and under INDI](../examples/figures/indi.svg)

| Setpoint | Plain inversion | INDI |
|---:|---:|---:|
| 0.5 rad/s | 0.41 | 0.50 |
| 1.0 rad/s | 0.73 | 1.00 |
| 1.5 rad/s | 1.00 | 1.50 |
| 2.0 rad/s | 1.24 | 2.00 |

The drag that the model lacks grows with the square of the rate, so inversion falls further behind
at each step. INDI has the same first-order response at every rate.

The simulated acceleration is perfect and immediate. A real one is noisy and filtered, and that
filter is what limits the bandwidth.

```sh
cargo run -p regulate-examples --example indi
```

**Worked example:** [aircraft pitch](../examples/aircraft.md), with an actuator lag and a 30%
aerodynamic model error.
