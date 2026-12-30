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
