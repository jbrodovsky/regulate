# Getting started

In `Cargo.toml`:

```toml
[dependencies]
regulate = "0.8"
nalgebra = "0.35"
```

`nalgebra` supplies the vectors and matrices of the model-based controllers. A PID loop does not
need it. `regulate` 0.8 needs version 0.35 exactly, because its API takes nalgebra's types (it also
re-exports the crate as `regulate::nalgebra`).

Before 1.0, a minor release (0.x) may contain breaking changes; the
[changelog](https://github.com/jbrodovsky/regulate/blob/main/CHANGELOG.md) marks them. This guide
follows the `main` branch.

## Features

| Flag    | Default | Enables |
|---------|---------|---------|
| `std`   | on      | `std` support (implies `alloc`) |
| `alloc` | on      | reserved for heap-sized plants, which are planned |
| `libm`  | off     | float math for `no_std` targets |
| `serde` | off     | load and save gains, limits and configurations, validated on load |

For a microcontroller, turn off the defaults, and nalgebra's too: leaving those on brings `std`
back, and the build fails.

```toml
[dependencies]
regulate = { version = "0.8", default-features = false, features = ["libm"] }
nalgebra = { version = "0.35", default-features = false }
```

PID, cascades, feedforward, gain schedules, setpoint ramps and sliding mode control work without `libm` as well.

## The shape of a program

Every program has the same three steps: describe the plant, build a controller, and close the
loop. Here a PI controller brings a motor to 300 rad/s from a 12 V supply. This code is compiled
and tested in CI (`regulate/tests/getting_started.rs`), so it is always current.

```rust
--8<-- "regulate/tests/getting_started.rs:program"
```

Paste it into `src/main.rs`, and `cargo run` prints:

```text
rise time:          89 ms
overshoot:          0.0 %
steady-state error: 0.002 rad/s
```

What to notice:

- The controller never sees `Motor`. The plant is there to simulate the loop. On hardware,
  `motor.output` becomes an encoder reading and `rk4_step` a PWM write, and the controller's lines
  stay as they are. The [DC motor example](examples/dc-motor.md) does exactly that.
- The actuator's limit goes into the controller, not after it. The first command of this step
  would be 30 V. Because the controller knows about the 12 V limit, its integrator waits while the
  output is saturated, and the speed does not overshoot. See [PID](controllers/pid.md).
- `time_step` is an argument of every update. A loop that jitters passes the period it measured.
- `update` returns a `Result`. A NaN from a broken sensor is an error, not a command, and the
  controller's state is as it was before the call. This program holds the last command. See
  [Errors](concepts/controller.md#errors).
- `step_metrics` measures the response, so a test can assert on it. Every example here checks
  itself that way.
- Everything also runs in `f32`, and nothing allocates except the two `Vec`s that record the run.

## Where next

- [Choosing a controller](controllers/index.md#choosing-one): which one fits your problem.
- [Plants and metrics](concepts/plants.md): model your own plant and check a design against it.
- [The controller interface](concepts/controller.md): errors, limits, and writing your own.
- [Examples](examples/index.md): complete loops, from a motor on a microcontroller to a quadrotor.
- [API reference](https://docs.rs/regulate) on docs.rs.
