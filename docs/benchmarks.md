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

Indicative numbers, `f64`, from a laptop (AMD Ryzen AI 9 HX PRO 370, rustc 1.100, `--release`).
Treat them as orders of magnitude; rerun on your own hardware.

| Benchmark | What it runs | Median |
|---|---|---|
| `pid_update_f64` | PID with derivative filter, rate limit and back-calculation | 14 ns |
| `lead_lag_update_f64` | Lead-lag at a fixed step (cached coefficients) | 2.5 ns |
| `state_feedback_4x2_update_f64` | Saturated LQR state feedback, 4 states, 2 inputs | 6.4 ns |
| `sliding_mode_update_f64` | Sliding mode control inside the boundary layer | 2.4 ns |
| `indi_3x3_update_f64` | INDI, 3 axes and 3 actuators | 7.8 ns |
| `attitude_update_f64` | Geometric attitude tracking on SO(3), with feedforward | 37 ns |
| `pose_update_f64` | Pose tracking on SE(3) (position loop around the attitude loop) | 59 ns |
| `redistributed_pinv_2x6_f64` | Redistributed pseudo-inverse, 2 axes, 6 actuators, saturating | 68 ns |
| `wls_2x6_f64` | Active-set weighted least squares, same problem | 1.2 µs |

## Embedded cycle counts

Not automated yet: it needs a board. The closest thing CI has is the PID firmware example under
QEMU (`just qemu`, see [Examples](examples/dc-motor.md#firmware-on-an-emulated-cortex-m4f)), which reports instructions per update with
`-icount`; that is an instruction count, not a cycle count. The method for a board, so results
are comparable:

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
| `sliding_mode_update` | | not yet measured |
| `indi_3x3_update` | | not yet measured |
| `attitude_update` | | not yet measured |
| `pose_update` | | not yet measured |
| `redistributed_pinv_2x6` | | not yet measured |
| `wls_2x6` | | not yet measured |
