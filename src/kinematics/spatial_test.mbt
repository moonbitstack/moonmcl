// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Spatial serial manipulator kinematics (PoE, modified DH, space Jacobian,
// manipulability, and LM damped least-squares IK) tests.

///|
test "SpatialArm PoE matches modified DH forward kinematics on a 3-link arm" {
  let half_pi = 1.5707963267948966
  let l1 = 0.5
  let l2 = 0.6
  // Craig modified DH for a spatial 3R arm (base yaw + shoulder pitch + elbow pitch)
  let dh_arm = @kinematics.SpatialArm::from_dh([
    @kinematics.DhParam::{
      a: 0.0,
      alpha: 0.0,
      d: l1,
      theta_offset: 0.0,
      q_min: -3.14,
      q_max: 3.14,
    },
    @kinematics.DhParam::{
      a: 0.0,
      alpha: half_pi,
      d: 0.0,
      theta_offset: 0.0,
      q_min: -3.14,
      q_max: 3.14,
    },
    @kinematics.DhParam::{
      a: l2,
      alpha: 0.0,
      d: 0.0,
      theta_offset: 0.0,
      q_min: -3.14,
      q_max: 3.14,
    },
  ])
  // Equivalent PoE definition at home pose
  let j1 = @kinematics.SpatialJoint::revolute((0.0, 0.0, 1.0), (0.0, 0.0, l1))
  let j2 = @kinematics.SpatialJoint::revolute((0.0, -1.0, 0.0), (0.0, 0.0, l1))
  let j3 = @kinematics.SpatialJoint::revolute((0.0, -1.0, 0.0), (l2, 0.0, l1))
  let home = @lie.Se3::new(@lie.So3::exp(half_pi, 0.0, 0.0), l2, 0.0, l1)
  let poe_arm = @kinematics.SpatialArm::new([j1, j2, j3], home)
  let q = @spec.vof([0.4, -0.3, 0.7])
  let t_dh = dh_arm.fk_se3(q)
  let t_poe = poe_arm.fk_se3(q)
  let err = t_dh.inverse().compose(t_poe).log()
  let norm = (err.0 * err.0 +
  err.1 * err.1 +
  err.2 * err.2 +
  err.3 * err.3 +
  err.4 * err.4 +
  err.5 * err.5).sqrt()
  assert_true(norm < 1.0e-10)
}

///|
test "SpatialArm 6-DoF space Jacobian matches finite differences and IK round-trips" {
  let j1 = @kinematics.SpatialJoint::revolute((0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
  let j2 = @kinematics.SpatialJoint::revolute((0.0, 1.0, 0.0), (0.0, 0.0, 0.4))
  let j3 = @kinematics.SpatialJoint::revolute((0.0, 1.0, 0.0), (0.5, 0.0, 0.4))
  let j4 = @kinematics.SpatialJoint::revolute((1.0, 0.0, 0.0), (0.9, 0.0, 0.4))
  let j5 = @kinematics.SpatialJoint::revolute((0.0, 1.0, 0.0), (0.9, 0.0, 0.4))
  let j6 = @kinematics.SpatialJoint::revolute((1.0, 0.0, 0.0), (1.1, 0.0, 0.4))
  let home = @lie.Se3::new(@lie.So3::identity(), 1.1, 0.0, 0.4)
  let arm = @kinematics.SpatialArm::new([j1, j2, j3, j4, j5, j6], home)
  let q = @spec.vof([0.3, -0.4, 0.6, 0.2, -0.5, 0.4])
  let jac = arm.space_jacobian(q)
  let eps = 1.0e-6
  for k in 0..<6 {
    let qp = @spec.vclone(q)
    let qm = @spec.vclone(q)
    @spec.vset(qp, k, @spec.vget(q, k) + eps)
    @spec.vset(qm, k, @spec.vget(q, k) - eps)
    let tp = arm.fk_se3(qp)
    let tm = arm.fk_se3(qm)
    // Space twist from tm to tp: log(tp * tm^-1) / (2 * eps)
    let (vx, vy, vz, wx, wy, wz) = tp.compose(tm.inverse()).log()
    let fd = [vx, vy, vz, wx, wy, wz]
    for r in 0..<6 {
      assert_true((@spec.mget(jac, r, k) - fd[r] / (2.0 * eps)).abs() < 1.0e-5)
    }
  }
  assert_true(arm.manipulability(q) > 1.0e-4)

  // IK round-trip from perturbed seed
  let target = arm.fk_se3(q)
  let seed = @spec.vof([0.2, -0.25, 0.45, 0.05, -0.35, 0.25])
  let solved = arm.ik_se3(
    target,
    seed,
    iterations=200,
    damping=0.02,
    tolerance=1.0e-7,
  )
  let err = target.compose(arm.fk_se3(solved).inverse()).log()
  let norm = (err.0 * err.0 +
  err.1 * err.1 +
  err.2 * err.2 +
  err.3 * err.3 +
  err.4 * err.4 +
  err.5 * err.5).sqrt()
  assert_true(norm < 1.0e-6)
}
