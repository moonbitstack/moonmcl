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
