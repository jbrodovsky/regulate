# Benchmarks

What one controller step costs. Two measurements: wall-clock time on a desktop, with
[criterion](https://docs.rs/criterion), and CPU cycles on a Cortex-M4F, the smallest target the
crate is built for in CI.

## Desktop timing

```sh
cargo bench -p regulate
```

The suite is `regulate/benches/controllers.rs`. Each benchmark times one `update` (or one
allocation) on warm state, which is what a control loop pays per step. HTML reports land in
`target/criterion/`.

Indicative numbers, `f64`, from a cloud CI-class machine (Intel Xeon @ 2.30 GHz, rustc 1.100,
`--release`). Treat them as orders of magnitude; rerun on your own hardware.

| Benchmark | What it runs | Median |
|---|---|---|
| `pid_update_f64` | PID with derivative filter, rate limit and back-calculation | 17 ns |
| `lead_lag_update_f64` | Lead-lag at a fixed step (cached coefficients) | 8 ns |
| `state_feedback_4x2_update_f64` | Saturated LQR state feedback, 4 states, 2 inputs | 9 ns |
| `redistributed_pinv_2x6_f64` | Redistributed pseudo-inverse, 2 axes, 6 actuators, saturating | 84 ns |
| `wls_2x6_f64` | Active-set weighted least squares, same problem | 1.3 µs |

## Embedded cycle counts

Not automated yet: it needs a board. The method, so results are comparable:

1. Build for `thumbv7em-none-eabihf` with `--release`, `--no-default-features --features libm`,
   and `f32` scalars (the FPU is single precision; `f64` is software-emulated and roughly an
   order of magnitude slower).
2. Enable the DWT cycle counter (`cortex_m::peripheral::DWT::enable_cycle_counter`), read
   `DWT::cycle_count()` before and after one `update`, and subtract the cost of an empty
   measurement.
3. Run each controller from warm state, as on the desktop, and report the median of 1000 steps,
   with the board, clock, flash wait states and whether the code runs from flash or RAM.

| Benchmark (`f32`) | Board | Cycles (median) |
|---|---|---|
| `pid_update` | | not yet measured |
| `lead_lag_update` | | not yet measured |
| `state_feedback_4x2_update` | | not yet measured |
| `redistributed_pinv_2x6` | | not yet measured |
| `wls_2x6` | | not yet measured |
