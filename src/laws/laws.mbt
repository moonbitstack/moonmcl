// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Formal Z3 (`moon prove`) invariants for moonmcl control, estimation, SLAM,
// occupancy mapping, trajectory optimization, and safety barrier contracts.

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

///|
/// Clamps a log-odds occupancy cell update into `[l_min, l_max]` without overflow.
pub fn occupancy_log_odds_clamped(
  current : Int32,
  delta : Int32,
  l_min : Int32,
  l_max : Int32,
) -> Int32 where {
  proof_require: l_min <= l_max &&
  l_min >= -10000 &&
  l_max <= 10000 &&
  current >= l_min &&
  current <= l_max &&
  delta >= -1000 &&
  delta <= 1000,
  proof_ensure: res => res >= l_min && res <= l_max,
} {
  let next = current + delta
  if next < l_min {
    l_min
  } else if next > l_max {
    l_max
  } else {
    next
  }
}

///|
/// Ensures KLD-adaptive AMCL particle count stays clamped inside `[p_min, p_max]`.
pub fn amcl_kld_count_bounded(
  proposed : Int32,
  p_min : Int32,
  p_max : Int32,
) -> Int32 where {
  proof_require: p_min >= 1 &&
  p_min <= p_max &&
  p_max <= 100000 &&
  proposed >= -100000 &&
  proposed <= 200000,
  proof_ensure: res => res >= p_min && res <= p_max,
} {
  if proposed < p_min {
    p_min
  } else if proposed > p_max {
    p_max
  } else {
    proposed
  }
}

///|
/// Verifies TOPP-RA velocity-squared interval `[lo, hi]` collapses safely when inverted.
pub fn toppra_interval_ordered(
  lo : Int32,
  hi : Int32,
) -> Int32 where {
  proof_require: lo >= 0 && hi >= 0 && lo <= 100000 && hi <= 100000,
  proof_ensure: res => res >= lo,
} {
  if hi < lo {
    lo
  } else {
    hi
  }
}

///|
/// Discrete-time CBF one-step safety invariance: if `h >= 0` and `h_next >= h - drop`
/// where `drop <= h`, then `h_next >= 0`.
pub fn cbf_discrete_safe(
  h : Int32,
  drop : Int32,
) -> Int32 where {
  proof_require: h >= 0 && h <= 100000 && drop >= 0 && drop <= h,
  proof_ensure: res => res >= 0 && res <= h,
} {
  h - drop
}

///|
/// Verifies `SE(2)` pose-graph normal-equation matrix dimension is strictly positive
/// and a multiple of `3`.
pub fn isam2_se2_dim_valid(
  poses : Int32,
) -> Int32 where {
  proof_require: poses >= 1 && poses <= 10000,
  proof_ensure: res => res == 3 * poses && res >= 3,
} {
  3 * poses
}

///|
/// Verifies `SE(3)` pose-graph normal-equation offset `6 * idx` stays in bounds.
pub fn isam2_se3_offset_in_bounds(
  poses : Int32,
  idx : Int32,
) -> Int32 where {
  proof_require: poses >= 1 && poses <= 10000 && idx >= 0 && idx < poses,
  proof_ensure: res => res >= 0 && res + 6 <= 6 * poses,
} {
  6 * idx
}

///|
/// Verifies flat index `row * cols + col` for a 2D occupancy grid stays in bounds.
pub fn grid_index_in_bounds(
  width : Int32,
  height : Int32,
  x : Int32,
  y : Int32,
) -> Int32 where {
  proof_require: width >= 1 &&
  height >= 1 &&
  width <= 1000 &&
  height <= 1000 &&
  x >= 0 &&
  x < width &&
  y >= 0 &&
  y < height,
  proof_ensure: res => res >= 0 && res >= y * width && res < y * width + width,
} {
  y * width + x
}

///|
/// Verifies `MPC` decision vector length `horizon * inputs` is strictly positive.
pub fn mpc_decision_dim_positive(
  horizon : Int32,
  inputs : Int32,
) -> Int32 where {
  proof_require: horizon >= 1 && horizon <= 200 && inputs >= 1 && inputs <= 64,
  proof_ensure: res => res >= horizon && res >= inputs,
} {
  horizon * inputs
}

///|
/// Verifies `TEASER++` inlier count never exceeds total correspondence count.
pub fn teaser_inliers_bounded(
  total : Int32,
  inliers : Int32,
) -> Int32 where {
  proof_require: total >= 0 &&
  total <= 100000 &&
  inliers >= 0 &&
  inliers <= total,
  proof_ensure: res => res >= 0 && res <= total,
} {
  total - inliers
}

///|
/// Verifies a parent link index in a Featherstone tree strictly precedes its child.
pub fn featherstone_parent_precedes_child(
  child : Int32,
  parent : Int32,
) -> Int32 where {
  proof_require: child >= 0 && child <= 256 && parent >= -1 && parent < child,
  proof_ensure: res => res < child,
} {
  parent
}
