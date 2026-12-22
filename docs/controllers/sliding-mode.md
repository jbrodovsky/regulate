# Sliding mode

Rejects a bounded disturbance or model error completely, without a model of it.

## Theory

Consider a second-order plant $\ddot{y} = f(y, \dot{y}) + b u + d$ whose dynamics $f$ and
disturbance $d$ are known only to within a bound. Sliding mode control picks a surface
$s = \dot{e} + \lambda e = 0$ on which the error obeys first-order dynamics,
$e \propto e^{-\lambda t}$, that do not depend on $f$ or $d$ at all. It then makes the surface attractive by
enforcing the sliding condition

$$
\tfrac{1}{2} \frac{d}{dt} s^2 \le -\eta \lvert s \rvert, \qquad \eta > 0
$$

which reaches $s = 0$ in a finite time, at most $\lvert s(0) \rvert / \eta$, and stays there.
The law $u = u_{\text{eq}} + k \operatorname{sign}(s)$ does this, where $u_{\text{eq}}$ holds
$\dot{s} = 0$ for the nominal model and $k$ is large enough to dominate the model error. Any
uncertainty that enters through the input channel is rejected exactly once sliding (Slotine and
Li, 1991).

The discontinuous sign function switches infinitely fast in theory, and at a finite sample rate
it chatters, which wears actuators and excites unmodeled dynamics. A boundary layer replaces it
with a steep linear band, trading exact invariance for an ultimate bound
$\lvert s \rvert \le \phi$, so $\lvert e \rvert \le \phi / \lambda$ in steady state.

## In regulate

[`nonlinear::SlidingMode`](https://docs.rs/regulate/latest/regulate/nonlinear/struct.SlidingMode.html) drives the sliding variable $s = \dot{e} + \lambda e$ (with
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
estimated by the caller, not differentiated inside. With only the value measured, a
[`FilteredDerivative`](compensators.md) gives the rate.

## Example

A 1 kg cart moves 1 m against an unknown force $d(t) = 0.3 + 0.5 \sin(1.5 t)$ N
(`regulate-examples/examples/sliding_mode.rs`). The controller knows only that it stays below 2 N:

```rust
--8<-- "regulate-examples/examples/sliding_mode.rs:design"
```

![Cart position and force with a thin and a wide boundary layer](../examples/figures/sliding_mode.svg)

The cart accelerates until it meets the surface at 0.4 s, and then follows $e^{-\lambda t}$ to the
target. The disturbance does not show in the position at all. The force shows what the boundary layer is for. Zoomed in on the
steady state:

![Steady-state position error and force with a thin and a wide boundary layer](../examples/figures/sliding_mode_layer.svg)

| Boundary layer $\phi$ | Bound $\phi / \lambda$ | Worst error | Mean change of force per period |
|---:|---:|---:|---:|
| 0.001 m/s | 1 mm | 2.9 mm | 3.25 N |
| 0.02 m/s | 20 mm | 5.8 mm | 0.002 N |

With the thin layer the force jumps between its extremes nearly every period. It even misses its
own bound, because the bound assumes a continuous controller: at 200 Hz the force cannot switch often enough to
stay in a layer that thin. The wide layer doubles the error and removes the chatter.

A good starting point is $\phi \ge k \Delta t$ for a unit mass, so that one period at full command
does not cross the layer. Here $k \Delta t = 0.01$ m/s.

```sh
cargo run -p regulate-examples --example sliding_mode
```
