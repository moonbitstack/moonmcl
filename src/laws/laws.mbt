// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

///|
/// Clamps a scalar control signal `u` to `[low, high]`.
pub fn pid_output_clamped(
  u : Int32,
  low : Int32,
  high : Int32,
) -> Int32 where {
  proof_require: low <= high &&
  u >= -1000000 &&
  u <= 1000000 &&
  low >= -1000000 &&
  high <= 1000000,
  proof_ensure: res => res >= low && res <= high,
} {
  if u < low {
    low
  } else if u > high {
    high
  } else {
    u
  }
}

///|
/// Advances a discrete step counter by a positive microsecond period `dt_us`.
pub fn timestep_positive(
  step : Int32,
  dt_us : Int32,
) -> Int32 where {
  proof_require: step >= 0 && step < 1000000 && dt_us > 0 && dt_us <= 1000000,
  proof_ensure: res => res > step,
} {
  step + dt_us
}

///|
/// Returns the element count `n * n` of an `n x n` state covariance matrix.
pub fn kalman_state_dim_matches_cov(
  n : Int32,
) -> Int32 where {
  proof_require: n >= 1 && n <= 1024,
  proof_ensure: res => res == n * n && res >= n,
} {
  n * n
}

///|
/// Sums non-negative acceleration, cruise and deceleration segment durations.
pub fn scurve_segment_sum_conserved(
  t_accel : Int32,
  t_cruise : Int32,
  t_decel : Int32,
) -> Int32 where {
  proof_require: t_accel >= 0 &&
  t_cruise >= 0 &&
  t_decel >= 0 &&
  t_accel <= 100000 &&
  t_cruise <= 100000 &&
  t_decel <= 100000,
  proof_ensure: res => res == t_accel + t_cruise + t_decel && res >= t_accel,
} {
  t_accel + t_cruise + t_decel
}
