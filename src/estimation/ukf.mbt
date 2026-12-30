// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Unscented Kalman Filter (`UnscentedKalman`) and Square-root Cholesky
// Unscented Kalman Filter (`SrUkf`) maintaining a lower-triangular Cholesky
// factor `S` such that `P = S S^T` (guaranteed PSD).

///|
/// The spread of the sigma points in the unscented transform.
#derive(Debug)
pub(all) struct UnscentedConfig {
  alpha : Double
  beta : Double
  kappa : Double
}

///|
/// Default unscented transform preset.
pub let unscented_config : UnscentedConfig = {
  alpha: 1.0e-3,
  beta: 2.0,
  kappa: 0.0,
}

///|
pub extend UnscentedConfig with @debug.Debug::{to_repr}

///|
/// An unscented Kalman filter.
pub(all) struct UnscentedKalman {
  model : &@spec.Model
  process : @vec.NDArray
  measurement : @vec.NDArray
  mut state : @vec.NDArray
  mut covariance : @vec.NDArray
  config : UnscentedConfig
}

///|
/// An unscented Kalman filter for any plant that implements the model contract.
pub fn UnscentedKalman::new(
  model~ : &@spec.Model,
  process~ : @vec.NDArray,
  measurement~ : @vec.NDArray,
  state~ : @vec.NDArray,
  covariance~ : @vec.NDArray,
  config~ : UnscentedConfig = unscented_config,
) -> UnscentedKalman raise @spec.Refused {
  let n = @spec.vlen(state)
  if @spec.mrows(covariance) != n || @spec.mcols(covariance) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(covariance), want=n)
  }
  if @spec.mrows(process) != n || @spec.mcols(process) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(process), want=n)
  }
  {
    model,
    process,
    measurement,
    state: @spec.vclone(state),
    covariance,
    config,
  }
}

///|
priv struct Sigma {
  points : Array[@vec.NDArray]
  means : Array[Double]
  covariances : Array[Double]
}

///|
fn sigma_points(
  state : @vec.NDArray,
  covariance : @vec.NDArray,
  config : UnscentedConfig,
) -> Sigma {
  let n = @spec.vlen(state)
  let lambda = config.alpha * config.alpha * (n.to_double() + config.kappa) -
    n.to_double()
  let raw = n.to_double() + lambda
  let scale = if raw > 1.0e-6 { raw } else { 1.0e-6 }
  let factor = matrix_sqrt(covariance)
  let spread = scale.sqrt()
  let points = Array::makei(2 * n + 1, fn(_) { @spec.vclone(state) })
  let means = Array::make(2 * n + 1, 0.0)
  let covariances = Array::make(2 * n + 1, 0.0)
  means[0] = lambda / scale
  covariances[0] = lambda / scale +
    (1.0 - config.alpha * config.alpha + config.beta)
  for i in 0..<n {
    let column = @spec.vscale(@spec.mcol(factor, i), spread)
    points[1 + i] = @spec.vadd(state, column)
    points[1 + n + i] = @spec.vsub(state, column)
    means[1 + i] = 1.0 / (2.0 * scale)
    means[1 + n + i] = 1.0 / (2.0 * scale)
    covariances[1 + i] = 1.0 / (2.0 * scale)
    covariances[1 + n + i] = 1.0 / (2.0 * scale)
  }
  { points, means, covariances, }
}

///|
fn weighted_mean(
  points : Array[@vec.NDArray],
  weights : Array[Double],
) -> @vec.NDArray {
  let mut mean = @spec.vzeros(@spec.vlen(points[0]))
  for i in 0..<points.length() {
    mean = @spec.vaxpy(mean, weights[i], points[i])
  }
  mean
}

///|
fn weighted_covariance(
  points : Array[@vec.NDArray],
  weights : Array[Double],
  mean : @vec.NDArray,
  noise : @vec.NDArray,
) -> @vec.NDArray {
  let n = @spec.vlen(mean)
  let mut out = noise
  for i in 0..<points.length() {
    let deviation = @spec.vsub(points[i], mean)
    let outer = @spec.mzeros(n, n)
    for r in 0..<n {
      for c in 0..<n {
        @spec.mset(
          outer,
          r,
          c,
          @spec.vget(deviation, r) * @spec.vget(deviation, c) * weights[i],
        )
      }
    }
    out = @spec.madd(out, outer)
  }
  out
}

///|
pub impl @spec.Estimator for UnscentedKalman with fn predict(self, u, dt) {
  let set = sigma_points(self.state, self.covariance, self.config)
  let propagated = Array::makei(set.points.length(), fn(i) {
    self.model.step(set.points[i], u, dt)
  })
  let mean = weighted_mean(propagated, set.means)
  self.state = mean
  self.covariance = weighted_covariance(
    propagated,
    set.covariances,
    mean,
    self.process,
  )
}

///|
pub impl @spec.Estimator for UnscentedKalman with fn correct(self, z) {
  let set = sigma_points(self.state, self.covariance, self.config)
  let projected = Array::makei(set.points.length(), fn(i) {
    self.model.observe(set.points[i])
  })
  let mean = weighted_mean(projected, set.means)
  let innovation_covariance = weighted_covariance(
    projected,
    set.covariances,
    mean,
    self.measurement,
  )
  let n = @spec.vlen(self.state)
  let m = @spec.vlen(mean)
  let cross = @spec.mzeros(n, m)
  for i in 0..<set.points.length() {
    let dx = @spec.vsub(set.points[i], self.state)
    let dz = @spec.vsub(projected[i], mean)
    for r in 0..<n {
      for c in 0..<m {
        @spec.madd_to(
          cross,
          r,
          c,
          @spec.vget(dx, r) * @spec.vget(dz, c) * set.covariances[i],
        )
      }
    }
  }
  let gain = @spec.mtrans(
    @spec.msolve(@spec.mtrans(innovation_covariance), @spec.mtrans(cross)),
  )
  self.state = @spec.vadd(self.state, @spec.mapply(gain, @spec.vsub(z, mean)))
  self.covariance = @spec.msub(
    self.covariance,
    @spec.mmul(@spec.mmul(gain, innovation_covariance), @spec.mtrans(gain)),
  )
}

///|
pub impl @spec.Estimator for UnscentedKalman with fn state(self) {
  @spec.vclone(self.state)
}

///|
pub impl @spec.Estimator for UnscentedKalman with fn covariance(self) {
  self.covariance
}

///|
pub extend UnscentedKalman with @spec.Estimator::{
  predict,
  correct,
  state,
  covariance,
}

///|
impl @debug.Debug for UnscentedKalman with fn to_repr(self) {
  @debug.Repr::literal("UnscentedKalman(" + @spec.vto_string(self.state) + ")")
}

///|
pub extend UnscentedKalman with @debug.Debug::{to_repr}

///|
/// Square-root Unscented Kalman Filter for any `&@spec.Model` plant.
pub struct SrUkf {
  model : &@spec.Model
  process_sqrt : @vec.NDArray
  meas_sqrt : @vec.NDArray
  config : UnscentedConfig
  mut state : @vec.NDArray
  mut cov_sqrt : @vec.NDArray
}

///|
/// Constructs an `SrUkf` from initial state, covariance, process and measurement
/// noise covariances (Cholesky-factored internally).
pub fn SrUkf::new(
  model~ : &@spec.Model,
  process~ : @vec.NDArray,
  measurement~ : @vec.NDArray,
  state~ : @vec.NDArray,
  covariance~ : @vec.NDArray,
  config~ : UnscentedConfig = unscented_config,
) -> SrUkf raise @spec.Refused {
  let process_sqrt = @spec.mcholesky(process)
  let meas_sqrt = @spec.mcholesky(measurement)
  let cov_sqrt = @spec.mcholesky(covariance)
  {
    model,
    process_sqrt,
    meas_sqrt,
    config,
    state: @spec.vclone(state),
    cov_sqrt,
  }
}

///|
/// Current state estimate.
pub fn SrUkf::state(self : SrUkf) -> @vec.NDArray {
  self.state
}

///|
/// Current covariance `P = S S^T`.
pub fn SrUkf::covariance(self : SrUkf) -> @vec.NDArray {
  @spec.mmul(self.cov_sqrt, @spec.mtrans(self.cov_sqrt))
}

///|
/// Computes sigma points and Merwe scaled weights `(wm, wc, gamma)`.
fn sr_sigma_points(
  x : @vec.NDArray,
  s : @vec.NDArray,
  cfg : UnscentedConfig,
) -> (Array[@vec.NDArray], Array[Double], Array[Double]) {
  let n = @spec.vlen(x)
  let nd = n.to_double()
  let lam = cfg.alpha * cfg.alpha * (nd + cfg.kappa) - nd
  let scale = (nd + lam).sqrt()
  let pts : Array[@vec.NDArray] = [@spec.vclone(x)]
  for i in 0..<n {
    let col = @spec.vscale(@spec.mcol(s, i), scale)
    pts.push(@spec.vadd(x, col))
  }
  for i in 0..<n {
    let col = @spec.vscale(@spec.mcol(s, i), scale)
    pts.push(@spec.vsub(x, col))
  }
  let count = 2 * n + 1
  let wm = Array::make(count, 0.5 / (nd + lam))
  let wc = Array::make(count, 0.5 / (nd + lam))
  wm[0] = lam / (nd + lam)
  wc[0] = lam / (nd + lam) + (1.0 - cfg.alpha * cfg.alpha + cfg.beta)
  (pts, wm, wc)
}

///|
/// Predicts the state and square-root covariance forward by `dt`.
pub fn SrUkf::predict(
  self : SrUkf,
  control : @vec.NDArray,
  dt : Double,
) -> Unit raise @spec.Refused {
  let n = @spec.vlen(self.state)
  let (pts, wm, wc) = sr_sigma_points(self.state, self.cov_sqrt, self.config)
  let prop = pts.map(fn(p) { self.model.step(p, control, dt) })
  let mean = @spec.vzeros(n)
  for k in 0..<prop.length() {
    for i in 0..<n {
      @spec.vset(mean, i, @spec.vget(mean, i) + wm[k] * @spec.vget(prop[k], i))
    }
  }
  let cov = @spec.mmul(self.process_sqrt, @spec.mtrans(self.process_sqrt))
  for k in 0..<prop.length() {
    let d = @spec.vsub(prop[k], mean)
    for i in 0..<n {
      for j in 0..<n {
        @spec.madd_to(cov, i, j, wc[k] * @spec.vget(d, i) * @spec.vget(d, j))
      }
    }
  }
  let sym = @spec.mscale(@spec.madd(cov, @spec.mtrans(cov)), 0.5)
  self.state = mean
  self.cov_sqrt = @spec.mcholesky(sym)
}

///|
/// Corrects the state and square-root covariance with measurement `z`.
pub fn SrUkf::correct(
  self : SrUkf,
  z : @vec.NDArray,
) -> Unit raise @spec.Refused {
  let n = @spec.vlen(self.state)
  let m = @spec.vlen(z)
  let (pts, wm, wc) = sr_sigma_points(self.state, self.cov_sqrt, self.config)
  let z_pts = pts.map(fn(p) { self.model.observe(p) })
  let z_mean = @spec.vzeros(m)
  for k in 0..<z_pts.length() {
    for i in 0..<m {
      @spec.vset(
        z_mean,
        i,
        @spec.vget(z_mean, i) + wm[k] * @spec.vget(z_pts[k], i),
      )
    }
  }
  let s_cov = @spec.mmul(self.meas_sqrt, @spec.mtrans(self.meas_sqrt))
  let pxz = @spec.mzeros(n, m)
  for k in 0..<z_pts.length() {
    let dx = @spec.vsub(pts[k], self.state)
    let dz = @spec.vsub(z_pts[k], z_mean)
    for i in 0..<m {
      for j in 0..<m {
        @spec.madd_to(
          s_cov,
          i,
          j,
          wc[k] * @spec.vget(dz, i) * @spec.vget(dz, j),
        )
      }
    }
    for i in 0..<n {
      for j in 0..<m {
        @spec.madd_to(pxz, i, j, wc[k] * @spec.vget(dx, i) * @spec.vget(dz, j))
      }
    }
  }
  let k_gain = @spec.mtrans(@spec.msolve(s_cov, @spec.mtrans(pxz)))
  let innov = @spec.vsub(z, z_mean)
  self.state = @spec.vadd(self.state, @spec.mapply(k_gain, innov))
  let p = self.covariance()
  let upd = @spec.msub(
    p,
    @spec.mmul(@spec.mmul(k_gain, s_cov), @spec.mtrans(k_gain)),
  )
  let sym = @spec.mscale(@spec.madd(upd, @spec.mtrans(upd)), 0.5)
  self.cov_sqrt = @spec.mcholesky(sym)
}
