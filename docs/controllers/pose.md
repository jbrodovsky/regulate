# Pose and translation

Moves a rigid body to a position and an attitude at the same time.

## Theory

The translational dynamics, $m \ddot{x} = m g + F$ in the world frame, are linear, so the
translational law is a PD loop with gravity compensation and acceleration feedforward, which
makes the position error obey a linear second-order equation exactly.

The force is computed in the world frame. A body whose thrusters are fixed to it needs that force
in body axes, $R^\top F$, so the translational loop has to know the attitude. The attitude loop does
not need to know the position.

## In regulate

[`geometric::PoseController`](https://docs.rs/regulate/latest/regulate/geometric/struct.PoseController.html) adds a translational loop for a fully actuated body of mass $m$
(thrusters, underwater vehicles, manipulator end effectors) and returns a body-frame `Wrench`:

$$
f = \operatorname{sat}\left( R^\top \left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right) \right),
\qquad e_x = x - x_d, \quad e_v = v - \dot{x}_d
$$

The force cancels gravity $g$ and feeds the reference acceleration forward, so each axis of the
position error obeys $m \ddot{e}_x + k_v \dot{e}_x + k_x e_x = 0$ whatever the attitude:
`PositionGains` $k_x = m \omega_n^2$, $k_v = 2 \zeta m \omega_n$ place it exactly. The torque comes
from the [attitude controller](attitude.md) it wraps.

[`geometric::TranslationController`](https://docs.rs/regulate/latest/regulate/geometric/struct.TranslationController.html) is that translational law on its own. From a
`TranslationReference` $(x_d, \dot{x}_d, \ddot{x}_d)$ and a measured `TranslationState` $(x, v)$
it returns the world-frame force, saturated per world axis:

$$
F = \operatorname{sat}\left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right)
$$

`PoseController` computes its force with the same law before rotating it into the body frame.
The three controllers are static laws, so they keep no state and `reset` does nothing.

## Example

A 10 kg inspection robot with thrusters in every direction moves 2.4 m while it turns 120°
(`regulate-examples/examples/pose.rs`). It floats, so gravity is zero:

```rust
--8<-- "regulate-examples/examples/pose.rs:design"
```

```rust
--8<-- "regulate-examples/examples/pose.rs:loop"
```

![Position, angle to go and body-frame force while a robot moves and turns](../examples/figures/pose.svg)

Each axis follows the critically damped response it was designed for. The forces in the bottom panel
look less simple, because the thrusters turn with the body. The controller accounts for that: the
path is the same as in a run without the turn, to within 0.1 mm.

```sh
cargo run -p regulate-examples --example pose
```

**Worked example:** [quadrotor](../examples/quadrotor.md), which uses `TranslationController` alone,
since it cannot push sideways.
