# Cascades

One loop inside another: the outer command is the inner setpoint.

## Theory

A cascade puts one loop inside another: the outer controller's command is the inner
controller's setpoint. A position loop drives a speed loop, which drives a voltage; an attitude
loop drives a rate loop, which drives a torque.

$$
r^{\text{in}}_k = \kappa_{\text{out}}\left(r_k, y^{\text{out}}_k\right), \qquad
u_k = \kappa_{\text{in}}\left(r^{\text{in}}_k, y^{\text{in}}_k\right)
$$

The inner loop rejects disturbances before they reach the outer variable and linearizes the
actuator for the outer loop. Give it the higher bandwidth, typically three to ten times the
outer loop's, so that the outer loop sees it as a short lag.

The inner loop is where the actuator saturates, and the outer loop does not see that limit. If
the outer loop has integral action, it keeps integrating toward an inner setpoint the inner loop
cannot follow, and overshoots once the inner loop comes out of saturation. Each loop's own
anti-windup does not help, because the outer loop's own output is not saturated. The remedy is
for the inner loop to report its saturation, and for the outer loop to stop integrating in that
direction.

## In regulate

Two traits carry the saturation from the inner loop to the outer one:

- `limits::Saturation` is `Unsaturated`, `Lower` or `Upper`: which limit, if any, held the last
  command. A controller that implements `limits::Saturating` reports it. A rate limit counts
  too, since it holds the command short of what the law asked for.
- A controller that implements `loops::Inhibit` takes it: `inhibit(direction)` holds its
  integrator for the next update in that direction only,

    $$
    I_k = I_{k-1} \quad \text{if} \quad
    \begin{cases}
    k_i e_k \Delta t_k > 0 & \text{and the inner loop is held at its upper limit, or} \\
    k_i e_k \Delta t_k < 0 & \text{and the inner loop is held at its lower limit,}
    \end{cases}
    $$

    and integrates as usual otherwise, before its own anti-windup acts.

`Pid` implements both. [`loops::Cascade<Outer, Inner>`](https://docs.rs/regulate/latest/regulate/loops/struct.Cascade.html) makes the calls each step and implements
`Controller` itself, with the pair $(y^{\text{out}}, y^{\text{in}})$ as its measurement and the
inner command as its output. Before each outer update it passes the inner loop's saturation from
the previous update. An update that returns an error leaves both loops unchanged. A cascade is
itself `Saturating` and `Inhibit`, so cascades nest: a position loop can drive a cascaded speed
and current loop.

The feedback assumes the inner loop is direct-acting: raising its setpoint raises its command,
as it does for a `Pid` with non-negative gains. Both loops run at the same rate. To run the
outer loop slower, make the same calls by hand at its rate: `outer.inhibit(inner.saturation())`
before each outer update.


## Example

A 1 kg cart moves 5 m, pushed by at most 1 N (`regulate-examples/examples/cascade.rs`). A position
loop drives a speed loop, which drives the force:

```rust
--8<-- "regulate-examples/examples/cascade.rs:cascade"
```

For comparison, the same two loops called by hand, without the call that passes the saturation
outward:

```rust
--8<-- "regulate-examples/examples/cascade.rs:by_hand"
```

![Cart position and force with and without saturation feedback between the loops](../examples/figures/cascade.svg)

The move is long enough to saturate the force. By hand, the position loop's integrator grows the
whole time and carries the cart 69% past its target. The cascade holds that integrator while the
force is saturated, and overshoots by 10%.

```sh
cargo run -p regulate-examples --example cascade
```

**Worked example:** [DC motor](../examples/dc-motor.md#a-position-servo), a position servo whose
brake is released late.
