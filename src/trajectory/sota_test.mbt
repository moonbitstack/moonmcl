// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Tests for `ToppraTrajectory` and `MincoTrajectory` / `corridor_minco`.

///|
test "minco trajectory interpolates endpoints accurately" {
  let traj = @trajectory.MincoTrajectory::new(
    [(0.0, 0.0, 0.0), (1.0, 2.0, 0.5), (3.0, 1.0, 1.0)],
    [1.0, 1.5],
  )
  let p0 = traj.position(0.0)
  let p_end = traj.position(traj.duration())
  assert_true((p0.0 - 0.0).abs() < 1.0e-9)
  assert_true((p0.1 - 0.0).abs() < 1.0e-9)
  assert_true((p_end.0 - 3.0).abs() < 1.0e-9)
  assert_true((p_end.1 - 1.0).abs() < 1.0e-9)
  assert_true((p_end.2 - 1.0).abs() < 1.0e-9)
}

///|
test "toppra_trajectory implements Trajectory boundary contract" {
  let bounds = Array::makei(11, fn(_) {
    @trajectory.PathBound::{
      sd_max: 2.0,
      a: 1.0,
      b: 0.0,
      low: -2.0,
      high: 2.0,
    }
  })
  let profile = @trajectory.toppra(bounds, sd_start=0.0, sd_end=0.0)
  let traj = @trajectory.ToppraTrajectory::new(profile)
  assert_true(traj.duration() > 0.0)
  assert_true((traj.sample(0.0).position - 0.0).abs() < 1.0e-9)
  assert_true((traj.sample(traj.duration()).position - 1.0).abs() < 1.0e-9)
}
