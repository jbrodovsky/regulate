# The controller interface

Every feedback law implements one trait,
[`Controller`](https://docs.rs/regulate/latest/regulate/trait.Controller.html):

```rust
pub trait Controller {
    type Scalar: Real;      // f32 or f64
    type Setpoint;
    type Measurement;       // a sensor value, or a state estimate
    type Output;            // always finite and bounded

    fn update(
        &mut self,
        setpoint: &Self::Setpoint,
        measurement: &Self::Measurement,
        time_step: Self::Scalar,
    ) -> Result<Self::Output, ControlError>;

    fn reset(&mut self);    // clears the state, keeps gains and limits
}
```

Setpoint and measurement are separate types because they often differ. A PID loop compares two
numbers. An attitude controller compares a desired rotation with a measured rotation and body rate.
An [LQI](../controllers/lqi.md) takes an output setpoint and a full state.

The trait is frozen for 1.0: code written against it today keeps compiling.

## The contract

- **Time is explicit.** Pass the time since the last update, in seconds. A time step that is not
  positive is an error.
- **Output is bounded.** An `Ok` command is finite and within the controller's limits.
- **Errors change nothing.** After an `Err`, the controller's state is exactly what it was before
  the call.
- **No panics, no allocation.** The crate is `no_std` and denies `unwrap`, `panic!` and unchecked
  indexing.

Blocks that shape a signal rather than drive an actuator
([compensators](../controllers/compensators.md), [feedforward](../controllers/feedforward.md)) keep
the same contract, except that they have no limits of their own.

## Errors

Everything that can fail returns a
[`ControlError`](https://docs.rs/regulate/latest/regulate/enum.ControlError.html):

| Variant | Meaning |
|---|---|
| `NonFinite` | a NaN or ±∞ in a setpoint, measurement, gain or result |
| `InvalidParameter` | a value outside its range: a time step that is not positive, a lower limit above the upper one, a singular matrix |
| `NotConverged` | an iterative solver (the Riccati equation, an allocator) did not settle |
| `DimensionMismatch` | sizes that do not match, such as unequal sample lists in `step_metrics` |

The enum is `#[non_exhaustive]`, so match with a `_` arm.

Because an error leaves the state alone, skipping a bad sample is safe:

```rust
--8<-- "regulate/tests/concepts_guide.rs:unchanged"
```

What to do with the actuator meanwhile is your decision, since only you know what is safe. Holding
the last command suits a single dropped sample. A run of errors usually calls for a fallback
controller or for switching off.

## Composing

Controllers combine by plain function calls. There is no block diagram, no runtime graph and no
`dyn Controller`. The output of one is the setpoint of the next ([cascades](../controllers/cascade.md)), a
schedule sets the gains before an update ([gain scheduling](../controllers/gain-scheduling.md)), an
estimate goes in as the measurement ([LQG](../controllers/lqg.md)).

Code that does not care which controller it runs is generic over the trait:

```rust
--8<-- "regulate/tests/concepts_guide.rs:generic_loop"
```

## Writing your own

Implement `Controller`, check the inputs before you touch the state, and return a command within
the limits. A thermostat's relay is the smallest interesting one:

```rust
--8<-- "regulate/tests/concepts_guide.rs:own_controller"
```

It now runs anywhere a `Pid` does:

```rust
--8<-- "regulate/tests/concepts_guide.rs:swap"
```
