// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Real-Time Iteration Nonlinear Model Predictive Control (`RTI-SQP NMPC`)
// over any `&@spec.Model` plant, delegating each condensed QP to `@moonopt/qp`.

///|
/// Configuration for the `Nmpc` real-time iteration controller.
#derive(Debug)
pub(all) struct NmpcConfig {
  /// Prediction horizon steps `N`.
  horizon : Int32
  /// Discretisation step duration `dt`.
  dt : Double
  /// Maximum QP iterations per control tick.
  iterations : Int32
  /// Input lower/upper bounds (same box for every input channel).
  input : Output
  /// Solver stopping tolerance.
  tolerance : Double
}

///|
/// Default `NmpcConfig` preset.
pub let nmpc_config : NmpcConfig = {
  horizon: 10,
  dt: 0.05,
  iterations: 200,
  input: output_unbounded,
  tolerance: 1.0e-7,
}

///|
/// Real-time iteration nonlinear MPC (`RTI-SQP`) backed by `@moonopt/qp`.
pub struct Nmpc {
  model : &@spec.Model
  state_weight : @vec.NDArray
  terminal_weight : @vec.NDArray
  input_weight : @vec.NDArray
  config : NmpcConfig
  warm_inputs : Array[@vec.NDArray]
}

///|
/// Constructs an `Nmpc` controller for any `&@spec.Model` plant.
pub fn Nmpc::new(
  model~ : &@spec.Model,
  state_weight~ : @vec.NDArray,
  input_weight~ : @vec.NDArray,
  terminal_weight? : @vec.NDArray,
  config~ : NmpcConfig = nmpc_config,
) -> Nmpc raise @spec.Refused {
  if config.horizon < 1 {
    raise @spec.Refused::Range(
      got=config.horizon.to_double(),
      low=1.0,
      high=200.0,
    )
  }
  if config.dt <= 0.0 {
    raise @spec.Refused::Gain(got=config.dt)
  }
  let m = @spec.mrows(input_weight)
  let tw = match terminal_weight {
    Some(w) => w
    None => state_weight
  }
  let warm_inputs = Array::makei(config.horizon, fn(_) { @spec.vzeros(m) })
  {
    model,
    state_weight,
    terminal_weight: tw,
    input_weight,
    config,
    warm_inputs,
  }
}

///|
/// Shifts the stored input trajectory forward by one step for hot-starting.
pub fn Nmpc::shift_warm_start(self : Nmpc) -> Unit {
  let n_h = self.config.horizon
  for k in 0..<(n_h - 1) {
    self.warm_inputs[k] = @spec.vclone(self.warm_inputs[k + 1])
  }
}

///|
/// Computes the input Jacobian `d step / d u` by central finite difference.
fn input_jacobian(
  model : &@spec.Model,
  x : @vec.NDArray,
  u : @vec.NDArray,
  dt : Double,
) -> @vec.NDArray {
  let n = @spec.vlen(x)
  let m = @spec.vlen(u)
  let eps = @spec.jacobian_step
  let b = @spec.mzeros(n, m)
  for j in 0..<m {
    let bump = @spec.vzeros(m)
    @spec.vset(bump, j, eps)
    let plus = model.step(x, @spec.vadd(u, bump), dt)
    let minus = model.step(x, @spec.vsub(u, bump), dt)
    for i in 0..<n {
      @spec.mset(
        b,
        i,
        j,
        (@spec.vget(plus, i) - @spec.vget(minus, i)) / (2.0 * eps),
      )
    }
  }
  b
}

///|
/// Executes one RTI-SQP iteration around the warm-started nominal trajectory
/// and returns the first optimal input `u_0`.
pub fn Nmpc::control(
  self : Nmpc,
  state~ : @vec.NDArray,
  target~ : @vec.NDArray,
) -> @vec.NDArray raise @spec.Refused {
  let n = @spec.vlen(state)
  let m = @spec.mrows(self.input_weight)
  if n <= 0 || m <= 0 {
    raise @spec.Refused::Empty
  }
  let h = self.config.horizon
  let dt = self.config.dt
  // Roll out nominal trajectory and linearise dynamics along it.
  let xs : Array[@vec.NDArray] = [@spec.vclone(state)]
  let a_list : Array[@vec.NDArray] = []
  let b_list : Array[@vec.NDArray] = []
  for k in 0..<h {
    let xk = xs[k]
    let uk = self.warm_inputs[k]
    a_list.push(self.model.step_jacobian(xk, uk, dt))
    b_list.push(input_jacobian(self.model, xk, uk, dt))
    xs.push(self.model.step(xk, uk, dt))
  }
  // Build condensed sensitivity matrices: d x_{k+1} = F_k d x_0 + sum_j G_{k,j} d u_j
  // Here d x_0 = 0, so only control sensitivities S_k (n x h*m) are needed.
  let total_u = h * m
  let p_mat = @spec.mzeros(total_u, total_u)
  let g_vec = @spec.vzeros(total_u)
  let s_list : Array[@vec.NDArray] = []
  for k in 0..<h {
    let sk = @spec.mzeros(n, total_u)
    if k > 0 {
      let prev = @spec.mmul(a_list[k], s_list[k - 1])
      for r in 0..<n {
        for c in 0..<total_u {
          @spec.mset(sk, r, c, @spec.mget(prev, r, c))
        }
      }
    }
    for r in 0..<n {
      for c in 0..<m {
        @spec.mset(sk, r, k * m + c, @spec.mget(b_list[k], r, c))
      }
    }
    s_list.push(sk)
    let w = if k == h - 1 { self.terminal_weight } else { self.state_weight }
    let err = @spec.vsub(xs[k + 1], target)
    let st = @spec.mtrans(sk)
    let w_sk = @spec.mmul(w, sk)
    let hess_k = @spec.mmul(st, w_sk)
    for r in 0..<total_u {
      for c in 0..<total_u {
        @spec.madd_to(p_mat, r, c, 2.0 * @spec.mget(hess_k, r, c))
      }
    }
    let grad_k = @spec.mapply(st, @spec.mapply(w, err))
    for i in 0..<total_u {
      @spec.vset(g_vec, i, @spec.vget(g_vec, i) + 2.0 * @spec.vget(grad_k, i))
    }
  }
  // Add input cost (u_k + du_k)^T R (u_k + du_k)
  for k in 0..<h {
    let ru = @spec.mapply(self.input_weight, self.warm_inputs[k])
    for i in 0..<m {
      @spec.vset(
        g_vec,
        k * m + i,
        @spec.vget(g_vec, k * m + i) + 2.0 * @spec.vget(ru, i),
      )
      for j in 0..<m {
        @spec.madd_to(
          p_mat,
          k * m + i,
          k * m + j,
          2.0 * @spec.mget(self.input_weight, i, j),
        )
      }
    }
  }
  // Box constraints: lower - u_k <= du_k <= upper - u_k
  let p = @spec.mto_rows(p_mat)
  let q = @spec.vto_array(g_vec)
  let a = @spec.mto_rows(@spec.meye(total_u))
  let lo = Array::make(total_u, 0.0)
  let hi = Array::make(total_u, 0.0)
  for k in 0..<h {
    for i in 0..<m {
      let col = k * m + i
      let uki = @spec.vget(self.warm_inputs[k], i)
      lo[col] = self.config.input.low - uki
      hi[col] = self.config.input.high - uki
    }
  }
  let res = @qp.solve_qp_prox(
    p,
    q,
    a,
    lo,
    hi,
    tol=self.config.tolerance,
    max_iter=self.config.iterations,
  )
  for k in 0..<h {
    for i in 0..<m {
      let idx = k * m + i
      @spec.vset(
        self.warm_inputs[k],
        i,
        @spec.vget(self.warm_inputs[k], i) + res.x[idx],
      )
    }
  }
  let u0 = @spec.vclone(self.warm_inputs[0])
  self.shift_warm_start()
  u0
}

///|
pub extend NmpcConfig with @debug.Debug::{to_repr}
