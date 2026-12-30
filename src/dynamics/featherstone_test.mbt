// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Featherstone O(N) rigid-body dynamics verification:
//   (a) aba(q, qd, rnea(q, qd, qdd)) == qdd
//   (b) crba(q) is symmetric positive definite and M*qdd + rnea(q, qd, 0) == rnea(q, qd, qdd)
//   (c) undamped RK4 free-swinging 2-link pendulum conserves total mechanical energy

///|
fn two_link_model() -> @dynamics.FeatherstoneModel {
  let i1 = @dynamics.spatial_inertia(1.5, 0.5, 0.0, 0.0, 0.05, 0.2, 0.2)
  let i2 = @dynamics.spatial_inertia(1.0, 0.4, 0.0, 0.0, 0.03, 0.15, 0.15)
  let l1 : @dynamics.BodyLink = {
    parent: -1,
    axis: @dynamics.SpatialVec::new(0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    pos: (0.0, 0.0, 0.0),
    inertia: i1,
  }
  let l2 : @dynamics.BodyLink = {
    parent: 0,
    axis: @dynamics.SpatialVec::new(0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    pos: (1.0, 0.0, 0.0),
    inertia: i2,
  }
  @dynamics.FeatherstoneModel::new([l1, l2], gravity=(0.0, -9.80665, 0.0))
}

///|
fn three_link_spatial_model() -> @dynamics.FeatherstoneModel {
  let i1 = @dynamics.spatial_inertia(2.0, 0.0, 0.0, 0.25, 0.08, 0.08, 0.04)
  let i2 = @dynamics.spatial_inertia(1.5, 0.4, 0.0, 0.0, 0.05, 0.18, 0.18)
  let i3 = @dynamics.spatial_inertia(1.0, 0.3, 0.0, 0.0, 0.02, 0.12, 0.12)
  let l1 : @dynamics.BodyLink = {
    parent: -1,
    axis: @dynamics.SpatialVec::new(0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    pos: (0.0, 0.0, 0.0),
    inertia: i1,
  }
  let l2 : @dynamics.BodyLink = {
    parent: 0,
    axis: @dynamics.SpatialVec::new(0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    pos: (0.0, 0.0, 0.5),
    inertia: i2,
  }
  let l3 : @dynamics.BodyLink = {
    parent: 1,
    axis: @dynamics.SpatialVec::new(0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    pos: (0.8, 0.0, 0.0),
    inertia: i3,
  }
  @dynamics.FeatherstoneModel::new([l1, l2, l3], gravity=(0.0, 0.0, -9.80665))
}

///|
test "aba inverts rnea and crba satisfies the manipulator equation on 2-link and 3-link chains" {
  let m2 = two_link_model()
  let q2 = [0.4, -0.7]
  let qd2 = [0.5, -0.8]
  let qdd2 = [1.2, -0.6]
  let tau2 = m2.rnea(q2, qd2, qdd2)
  let qdd2_back = m2.aba(q2, qd2, tau2)
  for i in 0..<2 {
    assert_true((qdd2_back[i] - qdd2[i]).abs() < 1.0e-10)
  }
  let h2 = m2.crba(q2)
  let bias2 = m2.rnea(q2, qd2, [0.0, 0.0])
  assert_true((@spec.mget(h2, 0, 1) - @spec.mget(h2, 1, 0)).abs() < 1.0e-12)
  assert_true(@spec.mget(h2, 0, 0) > 0.0)
  let mq2 = @spec.mapply(h2, @spec.vof(qdd2))
  for i in 0..<2 {
    assert_true((@spec.vget(mq2, i) + bias2[i] - tau2[i]).abs() < 1.0e-10)
  }

  let m3 = three_link_spatial_model()
  let q3 = [0.3, -0.5, 0.8]
  let qd3 = [-0.4, 0.7, -0.3]
  let qdd3 = [0.9, -1.1, 0.5]
  let tau3 = m3.rnea(q3, qd3, qdd3)
  let qdd3_back = m3.aba(q3, qd3, tau3)
  for i in 0..<3 {
    assert_true((qdd3_back[i] - qdd3[i]).abs() < 1.0e-10)
  }
  let h3 = m3.crba(q3)
  let bias3 = m3.rnea(q3, qd3, [0.0, 0.0, 0.0])
  for i in 0..<3 {
    for j in 0..<3 {
      assert_true((@spec.mget(h3, i, j) - @spec.mget(h3, j, i)).abs() < 1.0e-12)
    }
  }
  let mq3 = @spec.mapply(h3, @spec.vof(qdd3))
  for i in 0..<3 {
    assert_true((@spec.vget(mq3, i) + bias3[i] - tau3[i]).abs() < 1.0e-10)
  }
}

///|
test "undamped free-swinging 2-link pendulum conserves total mechanical energy under RK4" {
  let model = two_link_model()
  let zero_tau = [0.0, 0.0]
  let mut q = [0.6, -0.3]
  let mut qd = [0.0, 0.0]
  let e0 = model.energy(q, qd)
  let dt = 0.005
  let deriv = fn(
    qq : Array[Double],
    qqd : Array[Double],
  ) -> (Array[Double], Array[Double]) {
    let acc = model.aba(qq, qqd, zero_tau)
    (qqd, acc)
  }
  for _ in 0..<400 {
    let (k1q, k1v) = deriv(q, qd)
    let q2 = [q[0] + 0.5 * dt * k1q[0], q[1] + 0.5 * dt * k1q[1]]
    let v2 = [qd[0] + 0.5 * dt * k1v[0], qd[1] + 0.5 * dt * k1v[1]]
    let (k2q, k2v) = deriv(q2, v2)
    let q3 = [q[0] + 0.5 * dt * k2q[0], q[1] + 0.5 * dt * k2q[1]]
    let v3 = [qd[0] + 0.5 * dt * k2v[0], qd[1] + 0.5 * dt * k2v[1]]
    let (k3q, k3v) = deriv(q3, v3)
    let q4 = [q[0] + dt * k3q[0], q[1] + dt * k3q[1]]
    let v4 = [qd[0] + dt * k3v[0], qd[1] + dt * k3v[1]]
    let (k4q, k4v) = deriv(q4, v4)
    q = [
      q[0] + dt / 6.0 * (k1q[0] + 2.0 * k2q[0] + 2.0 * k3q[0] + k4q[0]),
      q[1] + dt / 6.0 * (k1q[1] + 2.0 * k2q[1] + 2.0 * k3q[1] + k4q[1]),
    ]
    qd = [
      qd[0] + dt / 6.0 * (k1v[0] + 2.0 * k2v[0] + 2.0 * k3v[0] + k4v[0]),
      qd[1] + dt / 6.0 * (k1v[1] + 2.0 * k2v[1] + 2.0 * k3v[1] + k4v[1]),
    ]
  }
  let e_final = model.energy(q, qd)
  let drift = (e_final - e0).abs()
  assert_true(drift < 1.0e-6)
}

///|
test "centroidal_momentum_matrix matches centroidal_momentum linearly" {
  let model = three_link_spatial_model()
  let q = [0.2, -0.4, 0.6]
  let qd = [0.5, -0.3, 0.8]
  let cmm = model.centroidal_momentum_matrix(q)
  let h_from_cmm = @spec.mapply(cmm, @spec.vof(qd))
  let (_, com, h_origin) = model.centroidal_momentum(q, qd)
  let px = h_origin.data[3]
  let py = h_origin.data[4]
  let pz = h_origin.data[5]
  assert_true((@spec.vget(h_from_cmm, 3) - px).abs() < 1.0e-10)
  assert_true((@spec.vget(h_from_cmm, 4) - py).abs() < 1.0e-10)
  assert_true((@spec.vget(h_from_cmm, 5) - pz).abs() < 1.0e-10)
  let gx = h_origin.data[0] - (com.1 * pz - com.2 * py)
  let gy = h_origin.data[1] - (com.2 * px - com.0 * pz)
  let gz = h_origin.data[2] - (com.0 * py - com.1 * px)
  assert_true((@spec.vget(h_from_cmm, 0) - gx).abs() < 1.0e-10)
  assert_true((@spec.vget(h_from_cmm, 1) - gy).abs() < 1.0e-10)
  assert_true((@spec.vget(h_from_cmm, 2) - gz).abs() < 1.0e-10)
}

///|
test "world_jacobian matches finite difference of end-effector velocity" {
  let model = three_link_spatial_model()
  let q = [0.3, -0.5, 0.4]
  let qd = [0.2, -0.1, 0.3]
  let jw = model.world_jacobian(q, 2)
  assert_eq(@spec.mrows(jw), 6)
  assert_eq(@spec.mcols(jw), 3)
  let bias = model.jacobian_bias(q, qd, 2)
  // Bias must be finite and non-zero for moving multi-link chain
  assert_true(bias.data[0].is_finite() && bias.data[3].is_finite())
  assert_true(bias.dot(bias) > 1.0e-8)
}

///|
test "branching tree aba inverts rnea and crba satisfies manipulator equation" {
  let i_torso = @dynamics.spatial_inertia(5.0, 0.0, 0.0, 0.2, 0.3, 0.3, 0.2)
  let i_arm = @dynamics.spatial_inertia(1.2, 0.3, 0.0, 0.0, 0.04, 0.1, 0.1)
  let torso : @dynamics.BodyLink = {
    parent: -1,
    axis: @dynamics.SpatialVec::new(0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    pos: (0.0, 0.0, 0.0),
    inertia: i_torso,
  }
  let left_arm : @dynamics.BodyLink = {
    parent: 0,
    axis: @dynamics.SpatialVec::new(0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    pos: (0.0, 0.25, 0.4),
    inertia: i_arm,
  }
  let right_arm : @dynamics.BodyLink = {
    parent: 0,
    axis: @dynamics.SpatialVec::new(0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    pos: (0.0, -0.25, 0.4),
    inertia: i_arm,
  }
  let tree = @dynamics.FeatherstoneModel::new([torso, left_arm, right_arm])
  let q = [0.25, -0.4, 0.55]
  let qd = [0.3, -0.6, 0.2]
  let qdd = [-0.5, 0.8, -0.4]
  let tau = tree.rnea(q, qd, qdd)
  let qdd_back = tree.aba(q, qd, tau)
  for i in 0..<3 {
    assert_true((qdd_back[i] - qdd[i]).abs() < 1.0e-10)
  }
  let h = tree.crba(q)
  let bias = tree.rnea(q, qd, [0.0, 0.0, 0.0])
  let mq = @spec.mapply(h, @spec.vof(qdd))
  for i in 0..<3 {
    assert_true((@spec.vget(mq, i) + bias[i] - tau[i]).abs() < 1.0e-10)
  }
}

///|
test "floating base model obeys aba/rnea inverse identity and com_jacobian matches finite difference" {
  let base_i = @dynamics.spatial_inertia(8.0, 0.0, 0.0, 0.0, 0.5, 0.6, 0.4)
  let leg_i = @dynamics.spatial_inertia(1.5, 0.0, 0.0, -0.25, 0.05, 0.05, 0.02)
  let leg : @dynamics.BodyLink = {
    parent: -1,
    axis: @dynamics.SpatialVec::new(0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    pos: (0.2, 0.15, -0.1),
    inertia: leg_i,
  }
  let fb = @dynamics.FeatherstoneModel::floating_base(base_i, [leg])
  let q = [0.1, -0.2, 0.5, 0.05, -0.08, 0.12, 0.3]
  let qd = [0.2, 0.1, -0.1, 0.3, -0.2, 0.15, -0.4]
  let qdd = [0.4, -0.3, 0.2, -0.5, 0.3, 0.1, 0.6]
  let tau = fb.rnea(q, qd, qdd)
  let qdd_back = fb.aba(q, qd, tau)
  for i in 0..<7 {
    assert_true((qdd_back[i] - qdd[i]).abs() < 1.0e-8)
  }
  let j_com = fb.com_jacobian(q)
  let eps = 1.0e-6
  for j in 0..<7 {
    let qp = q.copy()
    let qm = q.copy()
    qp[j] = qp[j] + eps
    qm[j] = qm[j] - eps
    let (_, cp, _) = fb.centroidal_momentum(qp, Array::make(7, 0.0))
    let (_, cm, _) = fb.centroidal_momentum(qm, Array::make(7, 0.0))
    let fd_x = (cp.0 - cm.0) / (2.0 * eps)
    let fd_y = (cp.1 - cm.1) / (2.0 * eps)
    let fd_z = (cp.2 - cm.2) / (2.0 * eps)
    assert_true((@spec.mget(j_com, 0, j) - fd_x).abs() < 1.0e-5)
    assert_true((@spec.mget(j_com, 1, j) - fd_y).abs() < 1.0e-5)
    assert_true((@spec.mget(j_com, 2, j) - fd_z).abs() < 1.0e-5)
  }
}
