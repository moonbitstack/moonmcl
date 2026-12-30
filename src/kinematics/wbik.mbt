// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Whole-body QP inverse kinematics (`WbikQp`) built on `@moonopt/qp`.

///|
/// Single task-space velocity objective `min || J qd - v_des ||_W^2`.
pub(all) struct WbikTask {
  /// Task Jacobian `m x n`.
  jacobian : @vec.NDArray
  /// Desired task velocity `m`.
  desired : @vec.NDArray
  /// Scalar task weight `w > 0`.
  weight : Double
}

///|
/// Configuration for `WbikQp` whole-body differential inverse kinematics.
pub(all) struct WbikConfig {
  /// Number of joint degrees of freedom.
  dof : Int32
  /// Lower joint velocity bounds `qd_min` (length `dof`).
  qd_min : @vec.NDArray
  /// Upper joint velocity bounds `qd_max` (length `dof`).
  qd_max : @vec.NDArray
  /// Tikhonov damping weight preventing singular blow-up.
  damping : Double
}

///|
/// Solves the weighted whole-body inverse kinematics QP:
/// `min_{qd} sum_k w_k || J_k qd - v_k ||^2 + damping || qd ||^2`
/// subject to `qd_min <= qd <= qd_max`.
pub fn wbik_solve(
  tasks : Array[WbikTask],
  config : WbikConfig,
) -> @vec.NDArray raise @spec.Refused {
  let n = config.dof
  if n <= 0 {
    raise @spec.Refused::Empty
  }
  let mut h_mat = @spec.mscale(@spec.meye(n), config.damping)
  let mut g_vec = @spec.vzeros(n)
  for task in tasks {
    let w = task.weight
    if w <= 0.0 {
      continue
    }
    let jt = @spec.mtrans(task.jacobian)
    h_mat = @spec.madd(h_mat, @spec.mscale(@spec.mmul(jt, task.jacobian), w))
    g_vec = @spec.vsub(g_vec, @spec.vscale(@spec.mapply(jt, task.desired), w))
  }
  let p = @spec.mto_rows(h_mat)
  let q = @spec.vto_array(g_vec)
  let a = @spec.mto_rows(@spec.meye(n))
  let lo = @spec.vto_array(config.qd_min)
  let hi = @spec.vto_array(config.qd_max)
  let res = @qp.solve_qp_prox(p, q, a, lo, hi, tol=1.0e-8, max_iter=400)
  @spec.vof(res.x[:])
}
