# Controllers

Each page has the theory in brief, the law as `regulate` implements it, and a runnable example with
plots. All of them implement or feed the same [`Controller` interface](../concepts/controller.md).

## Choosing one

1. **Start with [PID](pid.md).** One output, one actuator, no model: it is enough for most loops.
2. **You know the setpoint in advance, or have a model?** Add [feedforward](feedforward.md). It is the
   cheapest improvement there is, and it cannot make the loop unstable.
3. **The plant changes with an operating point?** [Schedule](gain-scheduling.md) the gains on it.
4. **You can measure something inside the plant,** such as a speed behind a position? Close a loop on it, in a
   [cascade](cascade.md). For a [heading](heading.md), one that turns the short way round.
5. **Noise, a setpoint that jumps, or one frequency that causes trouble?** Put a
   [filter, rate limiter, lead-lag or notch](compensators.md) around the loop.
6. **Several states or inputs, and a linear model?** Use [LQR](lqr.md), with
   [reference feedforward](lqr.md#reference-feedforward) for a setpoint that takes effort to hold, or
   [LQI](lqi.md) if there is a constant disturbance. Use [LQG](lqg.md) if some states are not measured, and
   [pole placement](pole-placement.md) if the specification is a set of poles.
7. **A body that rotates freely?** Control its [attitude](attitude.md) or [pose](pose.md) on the group itself.
8. **The model is poor but the error is bounded?** [Sliding mode](sliding-mode.md) needs only the bound. If you
   can measure acceleration, [INDI](indi.md) needs only the actuators' effectiveness.
9. **More actuators than axes?** Put [control allocation](allocation.md) after any of these.

## Comparison

| Controller | Needs a model | Signals | Integral action | Needs `std` or `libm` |
|---|---|---|:-:|:-:|
| [PID](pid.md) | no | one in, one out | yes | no |
| [Feedforward](feedforward.md) | inverse of the plant | one in, one out | with feedback | no |
| [Gain scheduling](gain-scheduling.md) | at a few operating points | any gains | as scheduled | no |
| [Cascades](cascade.md) | no | two loops | in each loop | no |
| [Heading and speed](heading.md) | drag, for the feedforward | heading, turn rate and speed | in the inner loops | no |
| [Filters and compensators](compensators.md) | frequency response | one in, one out | no | yes |
| [Pole placement](pole-placement.md) | linear | full state, one input | no | yes |
| [LQR](lqr.md) | linear | full state, any inputs | no | yes |
| [LQI](lqi.md) | linear | full state, any inputs | yes | yes |
| [LQG](lqg.md) | linear, and noise | outputs, any inputs | no | yes |
| [Attitude on SO(3)](attitude.md) | inertia | attitude and body rate | no | yes |
| [Pose and translation](pose.md) | mass and inertia | position, attitude and rates | no | yes |
| [Sliding mode](sliding-mode.md) | bound on the error | value and rate | no | no |
| [INDI](indi.md) | actuator effectiveness | acceleration and actuator position | acts like it | yes |
| [Control allocation](allocation.md) | actuator effectiveness | demand to actuators | no | yes |

[Pointing references](pointing.md) are not a controller. They build the setpoint for the attitude
controller from a direction to point in.
