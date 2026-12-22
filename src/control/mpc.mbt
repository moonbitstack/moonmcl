// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Receding-horizon linear MPC with input and rate-of-change constraints,
// solved via `moonopt/qp::solve_qp_prox` with warm-start support.

///|
/// Knobs of the model-predictive controller.
#derive(Debug)
pub(all) struct MpcConfig {
  horizon : Int32
  iterations : Int32
  penalty : Double
  input : Output
  rate : Output
}

///|
/// Default MPC preset: horizon 20, unbounded input and rate.
pub let mpc_config : MpcConfig = {
  horizon: 20,
  iterations: 600,
  penalty: 2.0,
  input: output_unbounded,
  rate: output_unbounded,
}

///|
/// Receding-horizon controller for a discrete linear plant with box limits on
/// the input and on its rate of change.
pub(all) struct Mpc {
  model : @spec.StateSpace
  state_weight : @vec.NDArray
  input_weight : @vec.NDArray
  config : MpcConfig
  mut previous : @vec.NDArray
  mut last_solution : Array[Double]
}

///|
/// Constructs an `Mpc` controller for a discrete `model`.
pub fn Mpc::new(
  model~ : @spec.StateSpace,
  state_weight~ : @vec.NDArray,
  input_weight~ : @vec.NDArray,
  config~ : MpcConfig = mpc_config,
) -> Mpc raise @spec.Refused {
  if !model.is_discrete() {
    raise @spec.Refused::Unreachable
  }
  if config.horizon < 1 {
    raise @spec.Refused::Range(
      got=config.horizon.to_double(),
      low=1.0,
      high=1.0e9,
    )
  }
  let n = @spec.mrows(model.a)
  if @spec.mrows(state_weight) != n || @spec.mcols(state_weight) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(state_weight), want=n)
  }
  let m = @spec.mcols(model.b)
  if @spec.mrows(input_weight) != m || @spec.mcols(input_weight) != m {
    raise @spec.Refused::Dimension(got=@spec.mrows(input_weight), want=m)
  }
  {
    model,
    state_weight,
    input_weight,
    config,
    previous: @spec.vzeros(m),
    last_solution: Array::make(m * config.horizon, 0.0),
  }
}

///|
/// Computes the next control action using `@qp.solve_qp_prox`.
pub fn Mpc::control(
  self : Mpc,
  state~ : @vec.NDArray,
  target~ : @vec.NDArray,
) -> @vec.NDArray raise @spec.Refused {
  let n = @spec.mrows(self.model.a)
  let m = @spec.mcols(self.model.b)
  let horizon = self.config.horizon
  if @spec.vlen(state) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(state), want=n)
  }
  if @spec.vlen(target) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(target), want=n)
  }
  let dt = match self.model.dt {
    Some(value) => value
    None => raise @spec.Refused::Unreachable
  }
  let sx = @spec.mzeros(n * horizon, n)
  let su = @spec.mzeros(n * horizon, m * horizon)
  let powers = Array::make(horizon + 1, @spec.meye(n))
  for i in 1..<=horizon {
    powers[i] = @spec.mmul(self.model.a, powers[i - 1])
  }
  for i in 0..<horizon {
    for r in 0..<n {
      for c in 0..<n {
        @spec.mset(sx, i * n + r, c, @spec.mget(powers[i + 1], r, c))
      }
    }
    for j in 0..<=i {
      let block = @spec.mmul(powers[i - j], self.model.b)
      for r in 0..<n {
        for c in 0..<m {
          @spec.mset(su, i * n + r, j * m + c, @spec.mget(block, r, c))
        }
      }
    }
  }
  let qbar = repeat_diagonal(self.state_weight, horizon)
  let rbar = repeat_diagonal(self.input_weight, horizon)
  let ref_vec = @spec.vzeros(n * horizon)
  for i in 0..<horizon {
    for r in 0..<n {
      @spec.vset(ref_vec, i * n + r, @spec.vget(target, r))
    }
  }
  let free = @spec.vsub(@spec.mapply(sx, state), ref_vec)
  let sut = @spec.mtrans(su)
  let h = @spec.mscale(
    @spec.madd(@spec.mmul(@spec.mmul(sut, qbar), su), rbar),
    2.0,
  )
  let f = @spec.vscale(@spec.mapply(@spec.mmul(sut, qbar), free), 2.0)
  let width = m * horizon
  let a_rows : Array[Array[Double]] = []
  let lo : Array[Double] = []
  let hi : Array[Double] = []
  // Input box constraints: I * u in [u_low, u_high]
  for k in 0..<width {
    let row = Array::make(width, 0.0)
    row[k] = 1.0
    a_rows.push(row)
    lo.push(self.config.input.low)
    hi.push(self.config.input.high)
  }
  // Input rate constraints: D * u in [d_low, d_high]
  let bound = self.config.rate.high * dt
  for k in 0..<horizon {
    for c in 0..<m {
      let idx = k * m + c
      let row = Array::make(width, 0.0)
      row[idx] = 1.0
      if k > 0 {
        row[(k - 1) * m + c] = -1.0
        lo.push(-bound)
        hi.push(bound)
      } else {
        let prev = @spec.vget(self.previous, c)
        lo.push(-bound + prev)
        hi.push(bound + prev)
      }
      a_rows.push(row)
    }
  }
  let res = @qp.solve_qp_prox(
    @spec.mto_rows(h),
    @spec.vto_array(f),
    a_rows,
    lo,
    hi,
    rho=if self.config.penalty > 0.0 { self.config.penalty } else { 1.0 },
    max_iter=self.config.iterations,
    tol=1.0e-8,
    warm_x=self.last_solution,
  )
  self.last_solution = res.x
  let command = @spec.vzeros(m)
  for c in 0..<m {
    let u = clamp_scalar(
      res.x[c],
      self.config.input.low,
      self.config.input.high,
    )
    @spec.vset(command, c, u)
    @spec.vset(self.previous, c, u)
  }
  command
}

///|
fn repeat_diagonal(block : @vec.NDArray, count : Int32) -> @vec.NDArray {
  let size = @spec.mrows(block)
  let out = @spec.mzeros(size * count, size * count)
  for i in 0..<count {
    for r in 0..<size {
      for c in 0..<size {
        @spec.mset(out, i * size + r, i * size + c, @spec.mget(block, r, c))
      }
    }
  }
  out
}

///|
pub extend MpcConfig with @debug.Debug::{to_repr}
