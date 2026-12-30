// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Tests for `manif`-style Lie group Jacobians and `WbikQp` whole-body IK.

///|
test "so3 left and right inverse Jacobians cancel forward Jacobians" {
  let (wx, wy, wz) = (0.3, -0.2, 0.4)
  let jl = @kinematics.so3_left_jac(wx, wy, wz)
  let jl_inv = @kinematics.so3_left_jac_inv(wx, wy, wz)
  assert_true(
    @spec.mapprox(@spec.mmul(jl, jl_inv), @spec.meye(3), tolerance=1.0e-10),
  )
  let jr = @kinematics.so3_right_jac(wx, wy, wz)
  let jr_inv = @kinematics.so3_right_jac_inv(wx, wy, wz)
  assert_true(
    @spec.mapprox(@spec.mmul(jr, jr_inv), @spec.meye(3), tolerance=1.0e-10),
  )
  // Small-angle branch must avoid 0/0 NaN
  let small_inv = @kinematics.so3_left_jac_inv(1.0e-9, 0.0, 0.0)
  assert_true(@spec.mis_finite(small_inv))
  assert_true(@spec.mapprox(small_inv, @spec.meye(3), tolerance=1.0e-7))
}

///|
test "wbik_solve tracks task velocity within joint velocity bounds" {
  let jac = @spec.mof([[1.0, 1.0]])
  let qd = @kinematics.wbik_solve(
    [{ jacobian: jac, desired: @spec.vof([4.0]), weight: 10.0, }],
    {
      dof: 2,
      qd_min: @spec.vof([-1.0, -1.0]),
      qd_max: @spec.vof([1.5, 1.5]),
      damping: 1.0e-3,
    },
  )
  assert_true(@spec.vget(qd, 0) <= 1.5 + 1.0e-4)
  assert_true(@spec.vget(qd, 1) <= 1.5 + 1.0e-4)
  assert_true(@spec.vget(qd, 0) >= 1.49)
  assert_true(@spec.vget(qd, 1) >= 1.49)
}

///|
test "wbik_solve_constrained enforces linear inequalities and joint limits" {
  let (lo, hi) = @kinematics.joint_limit_bounds(
    q=@spec.vof([0.9, 0.0]),
    q_min=@spec.vof([-1.0, -1.0]),
    q_max=@spec.vof([1.0, 1.0]),
    v_min=@spec.vof([-2.0, -2.0]),
    v_max=@spec.vof([2.0, 2.0]),
    dt=0.1,
  )
  assert_true((@spec.vget(hi, 0) - 1.0).abs() < 1.0e-9)
  let qd = @kinematics.wbik_solve_constrained(
    [
      {
        jacobian: @spec.mof([[1.0, 1.0]]),
        desired: @spec.vof([2.0]),
        weight: 10.0,
      },
    ],
    { dof: 2, qd_min: lo, qd_max: hi, damping: 1.0e-3, },
    [{ matrix: @spec.mof([[1.0, 1.0]]), upper: @spec.vof([1.2]), }],
  )
  assert_true(@spec.vget(qd, 0) + @spec.vget(qd, 1) <= 1.2 + 1.0e-3)
  assert_true(@spec.vget(qd, 0) <= 1.0 + 1.0e-3)
}

///|
test "wbik_solve_hierarchical preserves priority-0 task over conflicting priority-1 task" {
  let cfg : @kinematics.WbikConfig = {
    dof: 2,
    qd_min: @spec.vof([-5.0, -5.0]),
    qd_max: @spec.vof([5.0, 5.0]),
    damping: 1.0e-4,
  }
  // Priority 0: qd0 + qd1 = 1.0
  // Priority 1: conflicting task asking qd0 = 4.0 (feasible while keeping qd0 + qd1 = 1.0)
  let qd = @kinematics.wbik_solve_hierarchical(
    [
      [
        {
          jacobian: @spec.mof([[1.0, 1.0]]),
          desired: @spec.vof([1.0]),
          weight: 1.0,
        },
      ],
      [
        {
          jacobian: @spec.mof([[1.0, 0.0]]),
          desired: @spec.vof([4.0]),
          weight: 1.0,
        },
      ],
    ],
    cfg,
    [],
    eq_tol=1.0e-4,
  )
  let sum = @spec.vget(qd, 0) + @spec.vget(qd, 1)
  assert_true((sum - 1.0).abs() < 1.0e-3)
  assert_true((@spec.vget(qd, 0) - 4.0).abs() < 0.05)
}

///|
test "WbikQp combines se3 tracking, com balance, and friction cone constraints" {
  let qp = @kinematics.WbikQp::new({
    dof: 3,
    qd_min: @spec.vof([-10.0, -10.0, 0.0]),
    qd_max: @spec.vof([10.0, 10.0, 20.0]),
    damping: 1.0e-3,
  })
  // Friction cone with mu = 0.5 on variables (fx, fy, fz) at col 0
  qp.add_ineq(
    @kinematics.friction_cone_ineq(3, 0, 0.5, normal_min=2.0, normal_max=10.0),
  )
  let twist = @kinematics.se3_error_twist(
    @lie.Se3::identity(),
    @lie.Se3::exp(0.5, 0.0, 0.0, 0.0, 0.0, 0.0),
    gain=1.0,
  )
  assert_true((@spec.vget(twist, 3) - 0.5).abs() < 1.0e-9)
  let com_task = @kinematics.com_balance_task(
    @spec.mof([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
    (0.0, 0.0, 0.0),
    (8.0, 0.0, 5.0),
    gain=1.0,
    weight=10.0,
  )
  qp.add_task(com_task, level=0)
  let sol = qp.solve()
  let fx = @spec.vget(sol, 0)
  let fy = @spec.vget(sol, 1)
  let fz = @spec.vget(sol, 2)
  assert_true(fz >= 2.0 - 1.0e-3 && fz <= 10.0 + 1.0e-3)
  assert_true(fx.abs() <= 0.5 * fz + 1.0e-3)
  assert_true(fy.abs() <= 0.5 * fz + 1.0e-3)
}
