# Examples

The [controller pages](../controllers/index.md) each show one idea on the simplest plant that has it.
These examples are longer. Each takes one plant, starts from its equations, designs controllers for it,
and shows where they stop working.

All of them live in `regulate-examples`, a crate that is part of the repository but not published.
Every example runs with one command, prints the numbers quoted here, and exits with an error if a
result leaves its bounds. CI runs them all.

## The examples

- [Example harness](harness.md): the closed-loop simulation, metrics and figures the others share.
- [DC motor](dc-motor.md): speed and position control, anti-windup, bumpless transfer, and the same
  loop as firmware for an emulated Cortex-M4 and for a Nucleo board.
- [Cart-pole](cart-pole.md): an unstable plant under pole placement, LQR and LQI, on a track that
  tilts, and balancing on noisy sensors.
- [Quadrotor](quadrotor.md): thrust vectoring along a circle, wired from three generic blocks.
- [Aircraft pitch](aircraft.md): a gain schedule and a structural notch, then INDI and control
  allocation through a jammed surface.
- [Furnace](furnace.md): a slow plant with radiation loss and a heater that cannot cool.

## Coverage

| Controller | Basic example | DC motor | Cart-pole | Quadrotor | Aircraft | Furnace |
|---|---|:-:|:-:|:-:|:-:|:-:|
| [PID](../controllers/pid.md) | `pid` | ✓ | | | ✓ | ✓ |
| [Feedforward](../controllers/feedforward.md) | `feedforward` | | | ✓ | | ✓ |
| [Gain scheduling](../controllers/gain-scheduling.md) | `gain_scheduling` | | | | ✓ | ✓ |
| [Cascades](../controllers/cascade.md) | `cascade` | ✓ | | ✓ | | |
| [Heading and speed](../controllers/heading.md) | `heading_and_speed` | | | | | |
| [Filters and compensators](../controllers/compensators.md) | `filters`, `compensators` | | | | ✓ | |
| [Pole placement](../controllers/pole-placement.md) | `pole_placement` | | ✓ | | | |
| [LQR](../controllers/lqr.md) | `lqr`, `reference_feedforward` | | ✓ | | | |
| [LQI](../controllers/lqi.md) | `lqi` | | ✓ | | | |
| [LQG](../controllers/lqg.md) | `lqg` | | ✓ | | | |
| [Attitude on SO(3)](../controllers/attitude.md) | `attitude` | | | ✓ | | |
| [Pose and translation](../controllers/pose.md) | `pose` | | | ✓ | | |
| [Pointing references](../controllers/pointing.md) | `pointing` | | | ✓ | | |
| [Sliding mode](../controllers/sliding-mode.md) | `sliding_mode` | | | | | |
| [INDI](../controllers/indi.md) | `indi` | | | | ✓ | |
| [Control allocation](../controllers/allocation.md) | `allocation` | | | | ✓ | |

Run any of them with `cargo run -p regulate-examples --example <name>`. `just examples` runs them
all, and `just figures` redraws every plot on this site.

## Notation

| Symbol | Meaning |
|---|---|
| $x$, $\dot{x}$ | state and its rate |
| $u$ | command to the actuator |
| $y$, $r$ | output and its setpoint |
| $e = r - y$ | tracking error |
| $d$ | disturbance |
| $\Delta t$ | control period |
| $\tau$, $\omega_n$, $\zeta$ | time constant, natural frequency, damping ratio |
| $K$, $k_p$, $k_i$, $k_d$ | gains |

In the plots, black is the setpoint, blue is the design the page is about, orange and green are what
it is compared with, red is a limit, and grey is raw measurements.
