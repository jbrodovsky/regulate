# regulate { .crate-title }

<div class="crate-hero" markdown>

![regulate: Feedback control in Rust. Written the way the math is written.](assets/brand/banner-light.svg#only-light)
![regulate: Feedback control in Rust. Written the way the math is written.](assets/brand/banner-dark.svg#only-dark)

[Get started](getting-started.md){ .md-button .md-button--primary }
[API reference](https://docs.rs/regulate){ .md-button }
[crates.io](https://crates.io/crates/regulate){ .md-button }

</div>

Feedback control in Rust, written the way the math is written.

Controllers only ever see the plant through its model and its measurements. They never know what
vehicle or process they are driving. Building blocks (PID, feedforward, gain schedules,
filters, compensators, state feedback) compose by plain function calls, and every command is bounded and
finite. One `no_std`, panic-free API runs from a desktop simulation to a flight controller.

!!! warning "Status: 0.7, pre-1.0"
    Every controller on this site is implemented and tested. The `Controller` trait is frozen for
    1.0. The rest of the API may still change in a minor release (0.x) before then, and the
    [changelog](https://github.com/jbrodovsky/regulate/blob/main/CHANGELOG.md) marks what does.

## Feedback control

Every controller in the crate computes one bounded command per step:

$$
u_k = \operatorname{sat}_{[u_{\min},\, u_{\max}]}\big( \kappa(r_k, y_k, \Delta t_k) \big)
$$

where $r_k$ is the setpoint, $y_k$ the measurement or a state estimate, and $\kappa$ the control
law. The controller families differ in $\kappa$: what they assume about the plant, and what they
guarantee in return. A PID loop needs no model. An LQR needs a linear one and is optimal for it.
Sliding mode control needs only a bound on what the model misses. The
[controllers](controllers/index.md) section covers each one, with its theory, its interface and a
plot of it at work.

## Scope and non-goals

Scope is **feedback control of dynamical systems**: computing a bounded command from a setpoint
and a measurement, one step at a time, for any domain: aircraft, rovers, robot arms, motors,
thermal and process loops.

Non-goals for v1:

- State estimation. That is [`estimate`](https://jbrodovsky.github.io/estimate/)'s job, and
  `regulate` [consumes its output](controllers/lqg.md)
- Guidance and trajectory generation. These produce setpoints
- System identification and automatic tuning
- Nonlinear MPC and a built-in QP solver
- Vehicle models and mixers. These belong in downstream crates, or in the
  [examples](examples/index.md)
- Classical frequency-domain design tools (Bode, Nyquist, root locus)

## Layers

Each layer depends only on the ones above it:

| Layer | Role |
|---|---|
| [Plants and metrics](concepts/plants.md) | What is controlled: $\dot{x} = f(x, u)$, and how to measure a response |
| [The controller interface](concepts/controller.md) | One trait: setpoint and measurement in, bounded command out |
| [Controllers](controllers/index.md) | The control laws |
| Structures | How controllers combine: [cascades](controllers/cascade.md), [feedforward](controllers/feedforward.md), [gain schedules](controllers/gain-scheduling.md) |

## Roadmap

| Tier | Scope | Status |
|---|---|---|
| 1: the everyday loop | PID, cascades, feedforward, gain scheduling | released |
| 2: model-based design | LQR, LQI, LQG by composition, reference feedforward, pole placement, filters, lead-lag and notch | released |
| 3: advanced control | Geometric control on SO(3) and SE(3), sliding mode, INDI, control allocation | released |
| After v1 | Linear MPC, with the QP behind a solver trait | planned |
