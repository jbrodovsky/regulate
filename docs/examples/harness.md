# Example harness

The examples share a small harness: it closes a loop around a plant, records it, measures it, draws
it and checks it. It is not part of `regulate`, but it is a good starting point for testing your own design.

## Closing the loop

`simulate` runs a control law, given as a closure from the time and state to a command, against any
[`Plant`](../concepts/plants.md):

```rust
--8<-- "regulate-examples/src/harness.rs:simulate"
```

Between updates `hold` integrates the plant with the command held, in ten Runge-Kutta sub-steps,
because that is what a digital controller's output does. The result is a `Response`: the times,
outputs and commands of the run.

## The smallest complete example

This is the PID example, from the [PID page](../controllers/pid.md). The closure is the whole
controller side:

```rust
--8<-- "regulate-examples/examples/pid.rs:step"
```

Each controller is one value passed to it:

```rust
--8<-- "regulate-examples/examples/pid.rs:controllers"
```

## Measuring and checking

- `response.metrics(setpoint)` gives the rise time, overshoot, settling time and steady-state error
  of a step, from [`metrics::step_metrics`](../concepts/plants.md).
- `response.worst_error(start, reference)` gives the largest error after a time, for a moving
  setpoint.
- `check(condition, message)` turns a claim into an exit code. An example whose result
  changes fails in CI, so a plot on this site cannot quietly go out of date.

## Figures

With `--figure`, an example also draws its plots as SVG files in `docs/examples/figures/`:

```sh
cargo run -p regulate-examples --example pid -- --figure
```

The output is deterministic, so a diff in a figure means that behaviour changed.
