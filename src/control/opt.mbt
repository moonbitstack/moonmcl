// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// QP helpers delegating directly to `moonopt/qp::solve_qp_prox` and LP MPC
// delegating to `moonopt/simplex::solve_lp`. Zero private ADMM or penalty BFGS.

///|
/// The knobs of the box-constrained quadratic program.
#derive(Debug)
pub(all) struct QpConfig {
  iterations : Int32
  penalty : Double
  tolerance : Double
}

///|
/// Default QP preset.
pub let qp_config : QpConfig = {
  iterations: 600,
  penalty: 2.0,
  tolerance: 1.0e-8,
}

///|
/// Minimizer of `0.5 z' H z + f' z` inside box `[lower, upper]` delegated to
/// `@qp.solve_qp_prox`.
pub fn box_qp(
  h~ : @vec.NDArray,
  f~ : @vec.NDArray,
  lower~ : @vec.NDArray,
  upper~ : @vec.NDArray,
  config~ : QpConfig = qp_config,
) -> @vec.NDArray raise @spec.Refused {
  let n = @spec.vlen(f)
  if @spec.mrows(h) != n || @spec.mcols(h) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(h), want=n)
  }
  if @spec.vlen(lower) != n || @spec.vlen(upper) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(lower), want=n)
  }
  let p = @spec.mto_rows(h)
  let q = @spec.vto_array(f)
  let a = @spec.mto_rows(@spec.meye(n))
  let lo = @spec.vto_array(lower)
  let hi = @spec.vto_array(upper)
  let res = @qp.solve_qp_prox(
    p,
    q,
    a,
    lo,
    hi,
    rho=if config.penalty > 0.0 { config.penalty } else { 1.0 },
    max_iter=config.iterations,
    tol=config.tolerance,
  )
  let out = @spec.vzeros(n)
  for i in 0..<n {
    @spec.vset(out, i, clamp_scalar(res.x[i], lo[i], hi[i]))
  }
  out
}

///|
/// Solves box-constrained QP returning `(u, SolveResult)` via `@qp.solve_qp_prox`.
pub fn solve_mpc_qp(
  h~ : @vec.NDArray,
  f~ : @vec.NDArray,
  lower~ : @vec.NDArray,
  upper~ : @vec.NDArray,
  max_iter~ : Int32 = 400,
  tol~ : Double = 1.0e-7,
  rho~ : Double = 2.0,
) -> (@vec.NDArray, @optspec.SolveResult) raise @spec.Refused {
  let n = @spec.vlen(f)
  if n <= 0 {
    raise @spec.Refused::Empty
  }
  if @spec.mrows(h) != n || @spec.mcols(h) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(h), want=n)
  }
  if @spec.vlen(lower) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(lower), want=n)
  }
  if @spec.vlen(upper) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(upper), want=n)
  }
  let p = @spec.mto_rows(h)
  let q = @spec.vto_array(f)
  let a = @spec.mto_rows(@spec.meye(n))
  let lo = @spec.vto_array(lower)
  let hi = @spec.vto_array(upper)
  for i in 0..<n {
    if lo[i] > hi[i] {
      raise @spec.Refused::Range(got=lo[i], low=-1.0e9, high=hi[i])
    }
  }
  let res = @qp.solve_qp_prox(p, q, a, lo, hi, rho~, max_iter~, tol~)
  let out = @spec.vzeros(n)
  for i in 0..<n {
    @spec.vset(out, i, clamp_scalar(res.x[i], lo[i], hi[i]))
  }
  (out, res)
}

///|
/// Solves receding-horizon L1 tracking MPC `x_{k+1} = A x_k + B u_k` with
/// `lower <= u_k <= upper` using `moonopt/simplex::solve_lp`.
pub fn solve_linear_mpc_lp(
  a~ : @vec.NDArray,
  b~ : @vec.NDArray,
  state~ : @vec.NDArray,
  target~ : @vec.NDArray,
  lower~ : @vec.NDArray,
  upper~ : @vec.NDArray,
  horizon~ : Int32 = 4,
) -> (@vec.NDArray, @optspec.SolveResult) raise @spec.Refused {
  let nx = @spec.vlen(state)
  let nu = @spec.vlen(lower)
  if nx <= 0 || nu <= 0 {
    raise @spec.Refused::Empty
  }
  if @spec.mrows(a) != nx || @spec.mcols(a) != nx {
    raise @spec.Refused::Dimension(got=@spec.mrows(a), want=nx)
  }
  if @spec.mrows(b) != nx || @spec.mcols(b) != nu {
    raise @spec.Refused::Dimension(got=@spec.mcols(b), want=nu)
  }
  if @spec.vlen(target) != nx {
    raise @spec.Refused::Dimension(got=@spec.vlen(target), want=nx)
  }
  if @spec.vlen(upper) != nu {
    raise @spec.Refused::Dimension(got=@spec.vlen(upper), want=nu)
  }
  if horizon <= 0 {
    raise @spec.Refused::Range(got=horizon.to_double(), low=1.0, high=64.0)
  }
  for j in 0..<nu {
    if @spec.vget(lower, j) > @spec.vget(upper, j) {
      raise @spec.Refused::Range(
        got=@spec.vget(lower, j),
        low=-1.0e9,
        high=@spec.vget(upper, j),
      )
    }
  }
  let opt = @optspec.OptModel::new(sense=@optspec.Sense::Minimize)
  let u_vars : Array[Array[Int32]] = []
  let x_vars : Array[Array[Int32]] = []
  let s_vars : Array[Array[Int32]] = []
  for k in 0..<horizon {
    let uk : Array[Int32] = []
    for j in 0..<nu {
      let id = opt.add_var(
        "u_\{k}_\{j}",
        @spec.vget(lower, j),
        @spec.vget(upper, j),
      )
      uk.push(id)
    }
    u_vars.push(uk)
    let xk : Array[Int32] = []
    let sk : Array[Int32] = []
    for i in 0..<nx {
      let xid = opt.add_var("x_\{k + 1}_\{i}", -1.0e6, 1.0e6)
      let sid = opt.add_var("s_\{k + 1}_\{i}", 0.0, 1.0e6)
      opt.set_obj_coeff(sid, 1.0)
      xk.push(xid)
      sk.push(sid)
    }
    x_vars.push(xk)
    s_vars.push(sk)
  }
  for k in 0..<horizon {
    for i in 0..<nx {
      let terms : Array[(Int32, Double)] = [(x_vars[k][i], 1.0)]
      for j in 0..<nu {
        let bij = @spec.mget(b, i, j)
        if bij != 0.0 {
          terms.push((u_vars[k][j], -bij))
        }
      }
      let mut rhs = 0.0
      if k == 0 {
        for j in 0..<nx {
          rhs = rhs + @spec.mget(a, i, j) * @spec.vget(state, j)
        }
      } else {
        for j in 0..<nx {
          let aij = @spec.mget(a, i, j)
          if aij != 0.0 {
            terms.push((x_vars[k - 1][j], -aij))
          }
        }
      }
      opt.add_constraint("dyn_\{k}_\{i}", terms, @optspec.RelOp::Eq, rhs)
      let ti = @spec.vget(target, i)
      opt.add_constraint(
        "epi_pos_\{k}_\{i}",
        [(x_vars[k][i], 1.0), (s_vars[k][i], -1.0)],
        @optspec.RelOp::Le,
        ti,
      )
      opt.add_constraint(
        "epi_neg_\{k}_\{i}",
        [(x_vars[k][i], -1.0), (s_vars[k][i], -1.0)],
        @optspec.RelOp::Le,
        -ti,
      )
    }
  }
  let res = @simplex.solve_lp(opt)
  let u0 = @spec.vzeros(nu)
  for j in 0..<nu {
    @spec.vset(u0, j, res.x[u_vars[0][j].to_int()])
  }
  (u0, res)
}

///|
/// Clamps a scalar value into inclusive `[low, high]`.
pub fn clamp_scalar(value : Double, low : Double, high : Double) -> Double {
  if value < low {
    low
  } else if value > high {
    high
  } else {
    value
  }
}

///|
pub extend QpConfig with @debug.Debug::{to_repr}
