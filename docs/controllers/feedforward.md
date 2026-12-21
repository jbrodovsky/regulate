# Feedforward

Supplies most of the command from a model, so that feedback only has to correct what the model misses.

## Theory

A feedback loop reacts to error after it appears. A model of the plant can supply most of the
command in advance, leaving feedback to correct what the model misses. This is two-degree-of-
freedom control: feedback is tuned for disturbances and model error, feedforward for tracking
the reference. If the plant $P(s)$ were known exactly and invertible, $u_{\text{ff}} = P^{-1}(s)
\, r$ would make $y = r$ with no error at all. Feedforward sits outside the loop, so it cannot
destabilize it.

An exact inverse is rarely usable: it is improper for any plant with more poles than zeros, and
unstable for a non-minimum-phase plant. A low-order approximate inverse captures most of the
benefit. For a first-order lag $P(s) = K / (\tau s + 1)$:

$$
u_{\text{ff}} = P^{-1}(s) \, r = \frac{1}{K} r + \frac{\tau}{K} \dot{r}
$$

## In regulate

[`loops::Feedforward`](https://docs.rs/regulate/latest/regulate/loops/struct.Feedforward.html) computes

$$
u_{\text{ff}} = k_r r + k_v \dot{r}
$$

where $k_r$ inverts the plant's DC gain ($k_r = 1 / K$) and $k_v$ cancels a first-order lag
($k_v = \tau / K$) or viscous friction while the setpoint moves.

`Pid::update_with_feedforward` adds it **before** saturation:

$$
v_k = k_p e_k + I_k - k_d D_k + u_{\text{ff}, k}
$$

so the output limits, the rate limit and anti-windup all act on the total command. Adding
feedforward to the PID's output afterwards would let the sum exceed the limits while the
integrator, seeing an unsaturated output, kept winding up. `Pid::track_with_feedforward` keeps a
switch from manual bumpless while feedforward is active.

## Example

A first-order lag with $K = 2$ and $\tau = 0.5$ s follows a ramp
(`regulate-examples/examples/feedforward.rs`). The feedforward inverts the model. A second one does
so with a time constant that is 30% too long, since no model is exact:

```rust
--8<-- "regulate-examples/examples/feedforward.rs:design"
```

```rust
--8<-- "regulate-examples/examples/feedforward.rs:track"
```

![A ramp tracked by a PI loop with and without feedforward, and the tracking errors](../examples/figures/feedforward.svg)

The PI loop alone trails the ramp by 0.5: a PI loop on this plant always has a constant error on a
ramp. With the exact model the error is below 0.001, so the blue line covers the setpoint. With the
wrong model it peaks at 0.075, still seven times smaller than without feedforward, and feedback
removes it.

```sh
cargo run -p regulate-examples --example feedforward
```

**Worked examples:** [furnace](../examples/furnace.md), where the inverse is nonlinear;
[quadrotor](../examples/quadrotor.md), with acceleration, jerk and snap feedforward.
