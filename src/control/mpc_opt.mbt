///|
/// Solves box-constrained quadratic programming
/// `min_{lower <= u <= upper} 0.5 * u^T H u + f^T u`
/// via `moonopt/nlp` L-BFGS with smooth quadratic box-bound penalties.
pub fn solve_mpc_qp_bfgs(
  h~ : @linear.Mat,
  f~ : @linear.Vec,
  lower~ : @linear.Vec,
  upper~ : @linear.Vec,
  max_iter~ : Int32 = 200,
  tol~ : Double = 1.0e-6,
  penalty~ : Double = 1000.0,
) -> (@linear.Vec, @optspec.SolveResult) raise @linear.Refused {
  let n = f.len()
  if n <= 0 {
    raise @linear.Refused::Empty
  }
  if h.rows != n || h.cols != n {
    raise @linear.Refused::Dimension(got=h.rows, want=n)
  }
  if lower.len() != n {
    raise @linear.Refused::Dimension(got=lower.len(), want=n)
  }
  if upper.len() != n {
    raise @linear.Refused::Dimension(got=upper.len(), want=n)
  }
  if max_iter <= 0 {
    raise @linear.Refused::Range(got=max_iter.to_double(), low=1.0, high=1.0e9)
  }
  if tol <= 0.0 {
    raise @linear.Refused::Gain(got=tol)
  }
  let n_int = n.to_int()
  for i = 0; i < n_int; i = i + 1 {
    if lower.get(i) > upper.get(i) {
      raise @linear.Refused::Range(
        got=lower.get(i),
        low=-1.0e9,
        high=upper.get(i),
      )
    }
  }
  let obj = fn(u : Array[Double]) -> Double {
    let mut val = 0.0
    for i = 0; i < n_int; i = i + 1 {
      let ui = u[i]
      val = val + f.get(i) * ui
      let mut hu = 0.0
      for j = 0; j < n_int; j = j + 1 {
        hu = hu + h.get(i, j) * u[j]
      }
      val = val + 0.5 * ui * hu
      let lo = lower.get(i)
      let hi = upper.get(i)
      if ui < lo {
        let d = lo - ui
        val = val + penalty * d * d
      } else if ui > hi {
        let d = ui - hi
        val = val + penalty * d * d
      }
    }
    val
  }
  let grad = fn(u : Array[Double]) -> Array[Double] {
    let g = Array::make(n_int, 0.0)
    for i = 0; i < n_int; i = i + 1 {
      let mut gi = f.get(i)
      for j = 0; j < n_int; j = j + 1 {
        gi = gi + 0.5 * (h.get(i, j) + h.get(j, i)) * u[j]
      }
      let ui = u[i]
      let lo = lower.get(i)
      let hi = upper.get(i)
      if ui < lo {
        gi = gi - 2.0 * penalty * (lo - ui)
      } else if ui > hi {
        gi = gi + 2.0 * penalty * (ui - hi)
      }
      g[i] = gi
    }
    g
  }
  let init = Array::make(n_int, 0.0)
  for i = 0; i < n_int; i = i + 1 {
    init[i] = 0.5 * (lower.get(i) + upper.get(i))
  }
  let res = @nlp.solve_bfgs(obj, grad, init, max_iter~, tol~)
  let out = FixedArray::make(n_int, 0.0)
  for i = 0; i < n_int; i = i + 1 {
    let mut v = res.x[i]
    let lo = lower.get(i)
    let hi = upper.get(i)
    if v < lo {
      v = lo
    } else if v > hi {
      v = hi
    }
    out[i] = v
  }
  (@linear.Vec::from_fixed(out), res)
}

///|
/// Solves receding-horizon L1 tracking MPC `x_{k+1} = A x_k + B u_k` with
/// `lower <= u_k <= upper` using `moonopt/simplex::solve_lp`, returning the
/// first control vector `u_0` and the underlying `SolveResult`.
pub fn solve_linear_mpc_lp(
  a~ : @linear.Mat,
  b~ : @linear.Mat,
  state~ : @linear.Vec,
  target~ : @linear.Vec,
  lower~ : @linear.Vec,
  upper~ : @linear.Vec,
  horizon~ : Int32 = 4,
) -> (@linear.Vec, @optspec.SolveResult) raise @linear.Refused {
  let nx = state.len()
  let nu = lower.len()
  if nx <= 0 || nu <= 0 {
    raise @linear.Refused::Empty
  }
  if a.rows != nx || a.cols != nx {
    raise @linear.Refused::Dimension(got=a.rows, want=nx)
  }
  if b.rows != nx || b.cols != nu {
    raise @linear.Refused::Dimension(got=b.cols, want=nu)
  }
  if target.len() != nx {
    raise @linear.Refused::Dimension(got=target.len(), want=nx)
  }
  if upper.len() != nu {
    raise @linear.Refused::Dimension(got=upper.len(), want=nu)
  }
  if horizon <= 0 {
    raise @linear.Refused::Range(got=horizon.to_double(), low=1.0, high=64.0)
  }
  let nx_i = nx.to_int()
  let nu_i = nu.to_int()
  let h_i = horizon.to_int()
  for j = 0; j < nu_i; j = j + 1 {
    if lower.get(j) > upper.get(j) {
      raise @linear.Refused::Range(
        got=lower.get(j),
        low=-1.0e9,
        high=upper.get(j),
      )
    }
  }
  let opt = @optspec.OptModel::new(sense=@optspec.Sense::Minimize)
  let u_vars : Array[Array[Int32]] = []
  let x_vars : Array[Array[Int32]] = []
  let s_vars : Array[Array[Int32]] = []
  for k = 0; k < h_i; k = k + 1 {
    let uk : Array[Int32] = []
    for j = 0; j < nu_i; j = j + 1 {
      let id = opt.add_var("u_\{k}_\{j}", lower.get(j), upper.get(j))
      uk.push(id)
    }
    u_vars.push(uk)
    let xk : Array[Int32] = []
    let sk : Array[Int32] = []
    for i = 0; i < nx_i; i = i + 1 {
      let xid = opt.add_var("x_\{k + 1}_\{i}", -1.0e6, 1.0e6)
      let sid = opt.add_var("s_\{k + 1}_\{i}", 0.0, 1.0e6)
      opt.set_obj_coeff(sid, 1.0)
      xk.push(xid)
      sk.push(sid)
    }
    x_vars.push(xk)
    s_vars.push(sk)
  }
  // Dynamics: x_{k+1} - A x_k - B u_k = 0
  for k = 0; k < h_i; k = k + 1 {
    for i = 0; i < nx_i; i = i + 1 {
      let terms : Array[(Int32, Double)] = [(x_vars[k][i], 1.0)]
      for j = 0; j < nu_i; j = j + 1 {
        let bij = b.get(i, j)
        if bij != 0.0 {
          terms.push((u_vars[k][j], -bij))
        }
      }
      let mut rhs = 0.0
      if k == 0 {
        for j = 0; j < nx_i; j = j + 1 {
          rhs = rhs + a.get(i, j) * state.get(j)
        }
      } else {
        for j = 0; j < nx_i; j = j + 1 {
          let aij = a.get(i, j)
          if aij != 0.0 {
            terms.push((x_vars[k - 1][j], -aij))
          }
        }
      }
      opt.add_constraint("dyn_\{k}_\{i}", terms, @optspec.RelOp::Eq, rhs)
      // Epigraph L1 tracking: s_{k,i} >= x_{k+1,i} - target_i and s_{k,i} >= target_i - x_{k+1,i}
      let ti = target.get(i)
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
  let u0 = FixedArray::make(nu_i, 0.0)
  for j = 0; j < nu_i; j = j + 1 {
    u0[j] = res.x[u_vars[0][j].to_int()]
  }
  (@linear.Vec::from_fixed(u0), res)
}
