# Plants and metrics

To check a design, simulate the loop and measure the response. `regulate` ships the small amount of
machinery that needs, in the same `no_std` form as the controllers.

## Plants

[`plants::Plant`](https://docs.rs/regulate/latest/regulate/plants/trait.Plant.html) is a
continuous-time model with $N$ states, one input and one output:

$$
\dot{x} = f(x, u), \qquad y = h(x)
$$

Implement `derivative` and `output` for your own, as [Getting started](../getting-started.md)
does, or use one of the canonical ones:

| Plant | Model |
|---|---|
| `FirstOrderLag` | $\tau \dot{y} = K u - y$ |
| `MassSpringDamper` | $m \ddot{y} + c \dot{y} + k y = u$ |
| `DoubleIntegrator` | $\ddot{y} = u$ |
| `DcMotor` | $J \dot{\omega} = K_t i - b \omega$, $L \dot{i} = V - R i - K_t \omega$ |

`plants::rk4_step(&plant, &state, input, time_step)` advances any plant by one step of fourth-order
Runge-Kutta, with the input held constant as a digital controller holds it. If the plant has
dynamics faster than the control period, take several smaller steps per update. The examples'
[`hold`](../examples/harness.md) does that.

!!! note "One input, one output"
    `Plant` is for single-input, single-output models
    ([#76](https://github.com/jbrodovsky/regulate/issues/76)). For several inputs, use a linear
    model (below), or write the integrator yourself, as the
    [quadrotor example](../examples/quadrotor.md) does.

## State-space models

Model-based design starts from a linear model. A state-space model describes a plant by $N$
first-order equations, so several inputs and outputs are handled the same way as one:

$$
\dot{x} = A x + B u, \qquad y = C x + D u
$$

`linear::ContinuousStateSpace` holds it, with matrix sizes checked at compile time.
`discretize(time_step)` returns a `linear::DiscreteStateSpace`, $x_{k+1} = A_d x_k + B_d u_k$, by
zero-order hold:

$$
A_d = e^{A \Delta t}, \qquad B_d = \int_0^{\Delta t} e^{A \tau} d\tau \, B
$$

A digital controller holds its command constant between samples, so this is exact at the sample
instants, not an approximation.

```rust
--8<-- "regulate/tests/concepts_guide.rs:discretize"
```

The discrete matrices, `plant.a()` and `plant.b()`, are what [LQR](../controllers/lqr.md) and
[pole placement](../controllers/pole-placement.md) take.

A nonlinear plant is linearized about an equilibrium first: $A = \partial f / \partial x$ and
$B = \partial f / \partial u$ there. The [cart-pole example](../examples/cart-pole.md) works
through one, and then tests the design on the nonlinear plant.

## Step-response metrics

[`metrics::step_metrics`](https://docs.rs/regulate/latest/regulate/metrics/fn.step_metrics.html)
measures a sampled step response against its final value $y_\infty$. With the normalized response
$z(t) = (y(t) - y_0) / (y_\infty - y_0)$:

- **rise time**, the time $z$ takes to go from 10% to 90%;
- **overshoot**, $\max_t z(t) - 1$;
- **settling time**, after which $\lvert z(t) - 1 \rvert$ stays within 2%;
- **steady-state error**, $r - y_\infty$.

The last sample counts as the final value, so simulate until the response has settled.

```rust
--8<-- "regulate/tests/concepts_guide.rs:metrics"
```

A design usually predicts these numbers. Asserting on them in a test checks the controller, the
gains and your algebra together.
