// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// SE(2) and SE(3) Lie-group pose-graph SLAM loop-closure tests using the
// exact adjoint Jacobian.

///|
test "se2 pose graph closes a rotated 4-node square loop" {
  let half_pi = 1.5707963267948966
  let edge = @lie.Se2::exp(2.0, 0.0, 0.0).compose(
    @lie.Se2::exp(0.0, 0.0, half_pi),
  )
  // Ground truth corners of a 2x2 square with 90 deg turns at each corner
  let gt0 = @lie.Se2::identity()
  let gt1 = gt0.compose(edge)
  let gt2 = gt1.compose(edge)
  let gt3 = gt2.compose(edge)
  // Perturbed initial estimates (odometry drift)
  let init = [
    gt0,
    gt1.compose(@lie.Se2::exp(0.15, -0.1, 0.08)),
    gt2.compose(@lie.Se2::exp(-0.2, 0.18, -0.12)),
    gt3.compose(@lie.Se2::exp(0.25, 0.22, 0.15)),
  ]
  let factors = [
    @estimation.Se2Factor::{ from: 0, to: 1, measurement: edge, weight: 10.0, },
    @estimation.Se2Factor::{ from: 1, to: 2, measurement: edge, weight: 10.0, },
    @estimation.Se2Factor::{ from: 2, to: 3, measurement: edge, weight: 10.0, },
    @estimation.Se2Factor::{ from: 3, to: 0, measurement: edge, weight: 10.0, },
  ]
  let solved = @estimation.solve_se2_graph(init, factors, iterations=30)
  let gts = [gt0, gt1, gt2, gt3]
  for i in 0..<4 {
    let err = gts[i].inverse().compose(solved[i]).log()
    let norm = (err.0 * err.0 + err.1 * err.1 + err.2 * err.2).sqrt()
    assert_true(norm < 1.0e-6)
  }
}

///|
test "se3 pose graph closes a 4-node 3D loop with rotation" {
  let half_pi = 1.5707963267948966
  let edge = @lie.Se3::exp(1.0, 0.0, 0.2, 0.0, 0.0, half_pi)
  let gt0 = @lie.Se3::identity()
  let gt1 = gt0.compose(edge)
  let gt2 = gt1.compose(edge)
  let gt3 = gt2.compose(edge)
  // Close loop from node 3 back to node 0 with exact relative transform
  let close_edge = gt3.inverse().compose(gt0)
  let init = [
    gt0,
    gt1.compose(@lie.Se3::exp(0.1, -0.05, 0.04, 0.02, -0.03, 0.05)),
    gt2.compose(@lie.Se3::exp(-0.12, 0.08, -0.06, -0.04, 0.02, -0.06)),
    gt3.compose(@lie.Se3::exp(0.18, 0.12, 0.09, 0.03, 0.04, 0.08)),
  ]
  let factors = [
    @estimation.Se3Factor::{ from: 0, to: 1, measurement: edge, weight: 10.0, },
    @estimation.Se3Factor::{ from: 1, to: 2, measurement: edge, weight: 10.0, },
    @estimation.Se3Factor::{ from: 2, to: 3, measurement: edge, weight: 10.0, },
    @estimation.Se3Factor::{
      from: 3,
      to: 0,
      measurement: close_edge,
      weight: 10.0,
    },
  ]
  let solved = @estimation.solve_se3_graph(init, factors, iterations=30)
  let gts = [gt0, gt1, gt2, gt3]
  for i in 0..<4 {
    let err = gts[i].inverse().compose(solved[i]).log()
    let norm = (err.0 * err.0 +
    err.1 * err.1 +
    err.2 * err.2 +
    err.3 * err.3 +
    err.4 * err.4 +
    err.5 * err.5).sqrt()
    assert_true(norm < 1.0e-6)
  }
}

///|
test "se3 pose graph robust rejects gross outlier loop closure with dcs and geman-mcclure" {
  let step = @lie.Se3::exp(1.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  let poses = [
    @lie.Se3::exp(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    @lie.Se3::exp(1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    @lie.Se3::exp(2.0, 0.0, 0.0, 0.0, 0.0, 0.0),
  ]
  let factors : Array[@estimation.Se3Factor] = [
    { from: 0, to: 1, measurement: step, weight: 1.0, },
    { from: 1, to: 2, measurement: step, weight: 1.0, },
    {
      from: 0,
      to: 2,
      measurement: @lie.Se3::exp(15.0, 3.0, -2.0, 0.2, 0.0, 0.1),
      weight: 1.0,
    },
  ]
  let solved_dcs = @estimation.solve_se3_graph_robust(
    poses,
    factors,
    kernel=@estimation.RobustKernel::Dcs(1.0),
  )
  assert_true((solved_dcs[2].tx - 2.0).abs() < 0.25)
  assert_true(solved_dcs[2].ty.abs() < 0.25)
  let solved_gm = @estimation.solve_se3_graph_robust(
    poses,
    factors,
    kernel=@estimation.RobustKernel::GemanMcClure(1.0),
  )
  assert_true((solved_gm[2].tx - 2.0).abs() < 0.25)
  assert_true(solved_gm[2].ty.abs() < 0.25)
}

///|
test "solve_factors optimizes prior, gps, and range-bearing factors via sparse solver" {
  let truth_x = 1.0
  let truth_y = 2.0
  let truth_th = 0.25
  let lm = (5.0, 5.0)
  let dx = lm.0 - truth_x
  let dy = lm.1 - truth_y
  let range = (dx * dx + dy * dy).sqrt()
  let bearing = @math.atan2(dy, dx) - truth_th
  let prior : @estimation.PriorFactor = {
    offset: 0,
    target: [truth_x, truth_y, truth_th],
    weight: 0.5,
  }
  let gps : @estimation.GpsFactor = {
    offset: 0,
    position: [truth_x, truth_y],
    weight: 10.0,
  }
  let rb : @estimation.RangeBearingFactor = {
    offset: 0,
    landmark: lm,
    range,
    bearing,
    weight: 10.0,
  }
  let init = @spec.vof([1.3, 1.7, 0.05])
  let est = @estimation.solve_factors(init, [prior, gps, rb], iterations=25)
  assert_true((@spec.vget(est, 0) - truth_x).abs() < 1.0e-5)
  assert_true((@spec.vget(est, 1) - truth_y).abs() < 1.0e-5)
  assert_true((@spec.vget(est, 2) - truth_th).abs() < 1.0e-5)
}

///|
test "se2 pose graph scales to 40-node sparse loop closure" {
  let n = 40
  let step_angle = 2.0 * 3.141592653589793 / n.to_double()
  let edge = @lie.Se2::exp(0.5, 0.0, step_angle)
  let gt : Array[@lie.Se2] = [@lie.Se2::identity()]
  for i in 1..<n {
    gt.push(gt[i - 1].compose(edge))
  }
  let init : Array[@lie.Se2] = []
  let factors : Array[@estimation.Se2Factor] = []
  for i in 0..<n {
    let drift = if i == 0 { 0.0 } else { 0.02 * @math.sin(i.to_double()) }
    init.push(gt[i].compose(@lie.Se2::exp(drift, -drift, drift * 0.1)))
    factors.push({ from: i, to: (i + 1) % n, measurement: edge, weight: 10.0, })
  }
  let solved = @estimation.solve_se2_graph(init, factors, iterations=25)
  for i in 0..<n {
    let err = gt[i].inverse().compose(solved[i]).log()
    let norm = (err.0 * err.0 + err.1 * err.1 + err.2 * err.2).sqrt()
    assert_true(norm < 1.0e-4)
  }
}
