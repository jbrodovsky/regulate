# Furnace

A small electric kiln follows a firing schedule over five hours. It is slow, its dynamics change
tenfold with temperature, and its heater can heat but not cool.

## The system

The chamber at temperature $T$ gains the heater's power $P$ and loses heat by convection and
radiation. A thermocouple follows it with a lag:

$$
C \dot{T} = P - q(T), \qquad \tau_m \dot{T}_m = T - T_m, \qquad
q(T) = h (T - T_a) + \sigma \varepsilon A \left( T_K^4 - T_{a,K}^4 \right)
$$

with $C = 8$ kJ/K, $h = 1$ W/K, $\varepsilon A = 0.02$ m², $\tau_m = 10$ s and a 6 kW heater.
Linearized at one temperature it is a lag with time constant $C / q'(T)$:

| $T$ | Loss $q(T)$ | Time constant | $k_i$ |
|---:|---:|---:|---:|
| 20 °C | 0 W | 7180 s | 0.019 |
| 300 °C | 394 W | 4315 s | 0.031 |
| 600 °C | 1231 W | 1990 s | 0.067 |
| 900 °C | 3020 W | 961 s | 0.139 |

```rust
--8<-- "regulate-examples/src/furnace.rs:loss"
```

## Design

Cancelling the linearized pole gives a [PI](../controllers/pid.md) controller with a 60 s closed loop.
The proportional gain is the same at every temperature, and the integral gain is not:

```rust
--8<-- "regulate-examples/examples/furnace.rs:design"
```

Three things go on top:

- a [schedule](../controllers/gain-scheduling.md) of the gains on temperature;
- [feedforward](../controllers/feedforward.md) of the heat balance along the firing curve,
  $P = C \dot{r} + q(r)$. Its model has 15% too little radiation. The inverse is nonlinear, so it is
  written out rather than built from `loops::Feedforward`, and passed to
  `update_with_feedforward`;
- one-sided limits, `OutputLimits::new(0.0, 6000.0)`, so that the anti-windup knows the heater
  cannot cool.

```rust
--8<-- "regulate-examples/examples/furnace.rs:control"
```

## Results

The kiln ramps to 900 °C in 90 minutes, soaks for an hour, drops to 600 °C in 20 minutes and soaks
again. The comparison is a PI controller designed cold, with the same limits.

![Temperature, error and heater power over a five-hour firing](figures/furnace.svg)

| Largest error | PI designed cold | Feedforward and schedule |
|---|---:|---:|
| Heating | 21.3 K | 1.3 K |
| Cooling | 37.6 K | 28.8 K |

The cold design lags the ramp by 10 K and more as the furnace gets hotter, and takes most of
the soak to catch up. Its integral gain is seven times too small up there. With the model, the
controller corrects only what the model misses.

## Where it breaks

The cooling ramp asks for 15 K a minute. Below about 755 °C the losses are too small for that, and
the heater is already off. No controller can follow, and both fall behind, by 29 K at the end of the
ramp. What a controller can do is not make it worse: the integrators stop while the output is at zero, so both settle
at 600 °C without an undershoot. The remedy is a slower cooling ramp.

```sh
cargo run -p regulate-examples --example furnace
```
