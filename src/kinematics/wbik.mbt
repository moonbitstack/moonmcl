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
/// Linear inequality constraint `A qd <= b` for whole-body inverse kinematics
/// (joint position limits, collision avoidance planes, friction cone facets).
pub(all) struct WbikIneq {
  /// Constraint matrix `m x dof`.
  matrix : @vec.NDArray
  /// Upper bound vector `m`.
  upper : @vec.NDArray
}

///|
/// Builds joint position-limit velocity bounds `[qd_min, qd_max]` enforcing
/// `q_min <= q + dt * qd <= q_max` intersected with velocity bounds `[v_min, v_max]`.
pub fn joint_limit_bounds(
  q~ : @vec.NDArray,
  q_min~ : @vec.NDArray,
  q_max~ : @vec.NDArray,
  v_min~ : @vec.NDArray,
  v_max~ : @vec.NDArray,
  dt~ : Double,
  gain~ : Double = 1.0,
) -> (@vec.NDArray, @vec.NDArray) raise @spec.Refused {
  let n = @spec.vlen(q)
  if n == 0 ||
    @spec.vlen(q_min) != n ||
    @spec.vlen(q_max) != n ||
    @spec.vlen(v_min) != n ||
    @spec.vlen(v_max) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(q_min), want=n)
  }
  let inv_dt = if dt > 1.0e-9 { gain / dt } else { 0.0 }
  let lo = @spec.vzeros(n)
  let hi = @spec.vzeros(n)
  for i in 0..<n {
    let ql = (@spec.vget(q_min, i) - @spec.vget(q, i)) * inv_dt
    let qh = (@spec.vget(q_max, i) - @spec.vget(q, i)) * inv_dt
    let vl = @spec.vget(v_min, i)
    let vh = @spec.vget(v_max, i)
    let l = if ql > vl { ql } else { vl }
    let h = if qh < vh { qh } else { vh }
    @spec.vset(lo, i, l)
    @spec.vset(hi, i, if h < l { l } else { h })
  }
  (lo, hi)
}

///|
/// Solves the weighted whole-body inverse kinematics QP with optional general
/// linear inequality constraints `ineq.matrix * qd <= ineq.upper`:
/// `min_{qd} sum_k w_k || J_k qd - v_k ||^2 + damping || qd ||^2`
/// subject to `qd_min <= qd <= qd_max` and every `WbikIneq`.
pub fn wbik_solve_constrained(
  tasks : Array[WbikTask],
  config : WbikConfig,
  inequalities : Array[WbikIneq],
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
  for ineq in inequalities {
    let m = @spec.mrows(ineq.matrix)
    if @spec.mcols(ineq.matrix) != n || @spec.vlen(ineq.upper) != m {
      raise @spec.Refused::Dimension(got=@spec.mcols(ineq.matrix), want=n)
    }
    for r in 0..<m {
      let row = Array::makei(n, fn(c) { @spec.mget(ineq.matrix, r, c) })
      a.push(row)
      lo.push(-1.0e30)
      hi.push(@spec.vget(ineq.upper, r))
    }
  }
  let res = @qp.solve_qp_prox(p, q, a, lo, hi, tol=1.0e-8, max_iter=400)
  @spec.vof(res.x[:])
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
