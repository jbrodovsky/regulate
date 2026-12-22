# Benchmarks

What one controller step costs, measured two ways: wall-clock time on a desktop, with
[criterion](https://docs.rs/criterion), and instructions on a Cortex-M4F, the smallest target the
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
| `pid_update_f64` | PID with derivative filter, rate limit and back-calculation | 15 ns |
| `lead_lag_update_f64` | Lead-lag at a fixed step (cached coefficients) | 2.6 ns |
| `low_pass_update_f64` | First-order low-pass (cached coefficients) | 2.8 ns |
| `second_order_low_pass_update_f64` | Second-order low-pass (cached coefficients) | 7.8 ns |
| `filtered_derivative_update_f64` | Filtered derivative (cached coefficients) | 2.4 ns |
| `rate_limiter_update_f64` | Rate limiter, while ramping | 2.2 ns |
| `state_feedback_4x2_update_f64` | Saturated LQR state feedback, 4 states, 2 inputs | 6.6 ns |
| `reference_feedforward_4x2_update_f64` | The same with reference feedforward, for a moving setpoint | 7.5 ns |
| `sliding_mode_update_f64` | Sliding mode control inside the boundary layer | 2.4 ns |
| `indi_3x3_update_f64` | INDI, 3 axes and 3 actuators | 7.5 ns |
| `attitude_update_f64` | Geometric attitude tracking on SO(3), with feedforward | 37 ns |
| `pose_update_f64` | Pose tracking on SE(3) (position loop around the attitude loop) | 48 ns |
| `redistributed_pinv_2x6_f64` | Redistributed pseudo-inverse, 2 axes, 6 actuators, saturating | 71 ns |
| `wls_2x6_f64` | Active-set weighted least squares, same problem | 1.1 µs |

## Instructions on a Cortex-M4F

The same cases in `f32`, built with `--release` for `thumbv7em-none-eabihf` and run under QEMU
(`regulate-examples/benchmarks`):

--8<-- "regulate-examples/benchmarks/baseline.md"

These are instructions, not cycles. QEMU does not model the pipeline, the flash or the FPU's
timing. On a real Cortex-M4F most instructions take one cycle, but a division or a square root takes
14, a load usually takes 2, and slow flash adds wait states. Use the table to compare controllers with each
other, and to see whether one is anywhere near your budget. At 168 MHz and 1 kHz, the budget is
168,000 cycles per period.

Each case runs 1,000 times on warm state, timed as one batch with SysTick, and an empty loop is
subtracted. QEMU's `-icount` advances SysTick with the instructions executed, and a delay loop of
known length gives the scale:

```rust
--8<-- "regulate-examples/benchmarks/src/main.rs:report"
```

CI repeats the measurement on every pull request and fails if a count moves by more than 10% either
way, so the table stays true. `just qemu-benchmarks` runs the same check locally.

### Cycles on a board

Cycle counts need hardware, so none are given here. To take your own:

1. Build with `--release`, `--no-default-features --features libm`, and `f32` scalars. The FPU is single
   precision, and `f64` is emulated in software, roughly an order of magnitude slower.
2. Enable the DWT cycle counter (`cortex_m::peripheral::DWT::enable_cycle_counter`), read
   `DWT::cycle_count()` before and after one `update`, and subtract the cost of an empty
   measurement.
3. Run each controller from warm state and take the median of 1,000 steps. Note the board, the clock, the
   flash wait states, and whether the code runs from flash or RAM.
