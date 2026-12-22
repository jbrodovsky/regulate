# Gain scheduling

One controller whose gains follow the operating point.

## Theory

A nonlinear plant $\dot{x} = f(x, u, \sigma)$ whose dynamics change with an operating point
$\sigma$, such as airspeed, altitude or load, has an equilibrium and a linearization for each
frozen value of $\sigma$. Gain scheduling designs a linear controller at a few of those points
and interpolates between them as $\sigma$ moves. Each design inherits the guarantees of linear
control at its own point, but the scheduled loop is time-varying, and stability at every frozen
point does not imply stability while $\sigma$ changes. The classical justification (Shamma and
Athans, 1990) needs $\sigma$ to vary slowly compared with the closed-loop dynamics.

## In regulate

[`loops::Schedule<T, V, N>`](https://docs.rs/regulate/latest/regulate/loops/struct.Schedule.html) holds $N$
strictly increasing breakpoints $\sigma_i$ and $N$ values $v_i$, and interpolates linearly:

$$
v(\sigma) = (1 - \lambda) v_i + \lambda v_{i+1}, \qquad
\lambda = \frac{\sigma - \sigma_i}{\sigma_{i+1} - \sigma_i}, \qquad
\sigma_i \le \sigma \le \sigma_{i+1}
$$

Outside the table the value is held at the nearest end, so the schedule never extrapolates. The
values are anything that implements `loops::Interpolate`: a scalar, or a whole `pid::Gains`. The
table is a fixed-size array, so it needs no allocation.

A schedule is applied by a plain call each step, `pid.set_gains(schedule.evaluate(airspeed)?)`.
Because the integrator stores $k_i \int e \, dt$ rather than $\int e \, dt$, a changing $k_i$
does not bump the output. Schedule on a variable that moves slowly compared with the loop: a
schedule driven by the controlled variable itself can destabilize a loop that is stable at every
frozen operating point.

## Example

A roll-rate loop on an accelerating aircraft (`regulate-examples/examples/gain_scheduling.rs`).
The ailerons grow more effective with airspeed $V$, and the roll mode grows faster:

$$
\tau(V) \dot{p} = K(V) \delta - p, \qquad \tau(V) = \frac{8}{V}, \quad K(V) = 0.2 V
$$

A PI design cancels the roll mode at one airspeed. The schedule holds that design at 10, 20 and
30 m/s:

```rust
--8<-- "regulate-examples/examples/gain_scheduling.rs:design"
```

```rust
--8<-- "regulate-examples/examples/gain_scheduling.rs:schedule"
```

Each step evaluates the schedule and sets the gains before the update:

```rust
--8<-- "regulate-examples/examples/gain_scheduling.rs:loop"
```

![Roll rate following a square wave while the airspeed triples, with fixed and scheduled gains](../examples/figures/gain_scheduling.svg)

The gains designed at 10 m/s are fine there. As the aircraft accelerates the loop gain climbs, the
aileron's own lag starts to matter, and by 30 m/s each step overshoots by 19%. With the schedule the
response keeps its shape, and the last overshoot is 1%.

```sh
cargo run -p regulate-examples --example gain_scheduling
```

**Worked examples:** [aircraft pitch](../examples/aircraft.md), [furnace](../examples/furnace.md).
