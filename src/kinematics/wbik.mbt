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

///|
/// Computes the 6D `SE(3)` pose tracking error twist `[wx, wy, wz, vx, vy, vz]`
/// steering `current` toward `target` with proportional `gain`.
pub fn se3_error_twist(
  current : @lie.Se3,
  target : @lie.Se3,
  gain~ : Double = 1.0,
) -> @vec.NDArray {
  let (vx, vy, vz, wx, wy, wz) = current.inverse().compose(target).log()
  @spec.vof([gain * wx, gain * wy, gain * wz, gain * vx, gain * vy, gain * vz])
}

///|
/// Builds a centre-of-mass balance `WbikTask` steering `current` CoM toward
/// `target` using the 3xN CoM Jacobian `j_com`.
pub fn com_balance_task(
  j_com : @vec.NDArray,
  current : (Double, Double, Double),
  target : (Double, Double, Double),
  gain~ : Double = 1.0,
  weight~ : Double = 1.0,
) -> WbikTask {
  let desired = @spec.vof([
    gain * (target.0 - current.0),
    gain * (target.1 - current.1),
    gain * (target.2 - current.2),
  ])
  { jacobian: j_com, desired, weight, }
}

///|
/// Builds a linearized 4-sided Coulomb contact friction pyramid constraint
/// on force variables `(fx, fy, fz)` starting at column `force_col`:
/// `|fx| <= mu * fz`, `|fy| <= mu * fz`, `normal_min <= fz <= normal_max`.
pub fn friction_cone_ineq(
  dof : Int32,
  force_col : Int32,
  mu : Double,
  normal_min~ : Double = 0.0,
  normal_max~ : Double = 1.0e6,
) -> WbikIneq raise @spec.Refused {
  if dof <= 0 || force_col < 0 || force_col + 3 > dof {
    raise @spec.Refused::Dimension(got=force_col + 3, want=dof)
  }
  let mat = @spec.mzeros(6, dof)
  // Row 0:  fx - mu * fz <= 0
  @spec.mset(mat, 0, force_col, 1.0)
  @spec.mset(mat, 0, force_col + 2, -mu)
  // Row 1: -fx - mu * fz <= 0
  @spec.mset(mat, 1, force_col, -1.0)
  @spec.mset(mat, 1, force_col + 2, -mu)
  // Row 2:  fy - mu * fz <= 0
  @spec.mset(mat, 2, force_col + 1, 1.0)
  @spec.mset(mat, 2, force_col + 2, -mu)
  // Row 3: -fy - mu * fz <= 0
  @spec.mset(mat, 3, force_col + 1, -1.0)
  @spec.mset(mat, 3, force_col + 2, -mu)
  // Row 4: -fz <= -normal_min
  @spec.mset(mat, 4, force_col + 2, -1.0)
  // Row 5:  fz <= normal_max
  @spec.mset(mat, 5, force_col + 2, 1.0)
  {
    matrix: mat,
    upper: @spec.vof([0.0, 0.0, 0.0, 0.0, -normal_min, normal_max]),
  }
}

///|
/// Solves a strict lexicographic (hierarchical) whole-body QP across priority
/// `levels` (index `0` = highest priority). After solving level `k`, each
/// task velocity `J_k qd*` is locked within `+-eq_tol` as inequality bounds
/// for subsequent lower-priority levels.
pub fn wbik_solve_hierarchical(
  levels : Array[Array[WbikTask]],
  config : WbikConfig,
  inequalities : Array[WbikIneq],
  eq_tol~ : Double = 1.0e-5,
) -> @vec.NDArray raise @spec.Refused {
  let n = config.dof
  if n <= 0 || levels.length() == 0 {
    raise @spec.Refused::Empty
  }
  let acc_ineq = inequalities.copy()
  let mut qd = @spec.vzeros(n)
  for level in levels {
    if level.length() == 0 {
      continue
    }
    qd = wbik_solve_constrained(level, config, acc_ineq)
    for task in level {
      let achieved = @spec.mapply(task.jacobian, qd)
      let m = @spec.mrows(task.jacobian)
      let mat = @spec.mzeros(2 * m, n)
      let upper = @spec.vzeros(2 * m)
      for r in 0..<m {
        let v = @spec.vget(achieved, r)
        @spec.vset(upper, r, v + eq_tol)
        @spec.vset(upper, m + r, -v + eq_tol)
        for c in 0..<n {
          let jrc = @spec.mget(task.jacobian, r, c)
          @spec.mset(mat, r, c, jrc)
          @spec.mset(mat, m + r, c, -jrc)
        }
      }
      acc_ineq.push({ matrix: mat, upper, })
    }
  }
  qd
}

///|
/// Stateful hierarchical whole-body QP builder/controller wrapping `@moonopt/qp`.
pub struct WbikQp {
  config : WbikConfig
  levels : Array[Array[WbikTask]]
  inequalities : Array[WbikIneq]
}

///|
/// Creates a new `WbikQp` controller with the given joint bounds and damping.
pub fn WbikQp::new(config : WbikConfig) -> WbikQp {
  { config, levels: [], inequalities: [], }
}

///|
/// Appends a task at the specified priority `level` (`0` = highest priority).
pub fn WbikQp::add_task(
  self : WbikQp,
  task : WbikTask,
  level~ : Int32 = 0,
) -> Unit {
  let idx = if level < 0 { 0 } else { level }
  while self.levels.length() <= idx {
    self.levels.push([])
  }
  self.levels[idx].push(task)
}

///|
/// Appends a hard linear inequality constraint `A qd <= b`.
pub fn WbikQp::add_ineq(self : WbikQp, ineq : WbikIneq) -> Unit {
  self.inequalities.push(ineq)
}

///|
/// Solves all registered tasks as a single weighted QP.
pub fn WbikQp::solve(self : WbikQp) -> @vec.NDArray raise @spec.Refused {
  let all : Array[WbikTask] = []
  for level in self.levels {
    for task in level {
      all.push(task)
    }
  }
  wbik_solve_constrained(all, self.config, self.inequalities)
}

///|
/// Solves all registered tasks with strict lexicographic priority levels.
pub fn WbikQp::solve_hierarchical(
  self : WbikQp,
  eq_tol~ : Double = 1.0e-5,
) -> @vec.NDArray raise @spec.Refused {
  wbik_solve_hierarchical(self.levels, self.config, self.inequalities, eq_tol~)
}
