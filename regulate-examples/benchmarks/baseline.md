| Benchmark | What it runs | Instructions |
|---|---|---:|
| `pid_update` | PID with derivative filter, rate limit and back-calculation | 100 |
| `lead_lag_update` | Lead-lag at a fixed step (cached coefficients) | 34 |
| `low_pass_update` | First-order low-pass (cached coefficients) | 18 |
| `second_order_low_pass_update` | Second-order low-pass (cached coefficients) | 40 |
| `filtered_derivative_update` | Filtered derivative (cached coefficients) | 18 |
| `rate_limiter_update` | Rate limiter, while ramping | 20 |
| `state_feedback_4x2_update` | Saturated LQR state feedback, 4 states, 2 inputs | 82 |
| `reference_feedforward_4x2_update` | The same with reference feedforward, for a moving setpoint | 98 |
| `sliding_mode_update` | Sliding mode control inside the boundary layer | 50 |
| `indi_3x3_update` | INDI, 3 axes and 3 actuators | 102 |
| `attitude_update` | Geometric attitude tracking on SO(3), with feedforward | 280 |
| `pose_update` | Pose tracking on SE(3) (position loop around the attitude loop) | 445 |
| `redistributed_pinv_2x6` | Redistributed pseudo-inverse, 2 axes, 6 actuators, saturating | 723 |
| `wls_2x6` | Active-set weighted least squares, same problem | 7032 |
