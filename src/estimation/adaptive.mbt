///|
/// An extended Kalman filter using the model's Jacobians.
pub(all) struct ExtendedKalman {
  model : &@spec.Model
  process : @vec.NDArray
  measurement : @vec.NDArray
  mut state : @vec.NDArray
  mut covariance : @vec.NDArray
}

///|
/// An extended Kalman filter for any plant that implements the model contract.
pub fn ExtendedKalman::new(
  model~ : &@spec.Model,
  process~ : @vec.NDArray,
  measurement~ : @vec.NDArray,
  state~ : @vec.NDArray,
  covariance~ : @vec.NDArray,
) -> ExtendedKalman raise @spec.Refused {
  let n = @spec.vlen(state)
  if @spec.mrows(covariance) != n || @spec.mcols(covariance) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(covariance), want=n)
  }
  if @spec.mrows(process) != n || @spec.mcols(process) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(process), want=n)
  }
  let m = @spec.mrows(measurement)
  if @spec.mcols(measurement) != m {
    raise @spec.Refused::Dimension(got=@spec.mcols(measurement), want=m)
  }
  { model, process, measurement, state: @spec.vclone(state), covariance, }
}

///|
pub impl @spec.Estimator for ExtendedKalman with fn predict(self, u, dt) {
  let transition = self.model.step_jacobian(self.state, u, dt)
  self.state = self.model.step(self.state, u, dt)
  let propagated = @spec.mmul(
    @spec.mmul(transition, self.covariance),
    @spec.mtrans(transition),
  )
  self.covariance = @spec.madd(propagated, self.process)
}

///|
pub impl @spec.Estimator for ExtendedKalman with fn correct(self, z) {
  let observation = self.model.observe_jacobian(self.state)
  let ot = @spec.mtrans(observation)
  let predicted = self.model.observe(self.state)
  let innovation = @spec.vsub(z, predicted)
  let s = @spec.madd(
    @spec.mmul(@spec.mmul(observation, self.covariance), ot),
    self.measurement,
  )
  let gain = @spec.mtrans(
    @spec.msolve(s, @spec.mmul(observation, self.covariance)),
  )
  let n = @spec.vlen(self.state)
  self.state = @spec.vadd(self.state, @spec.mapply(gain, innovation))
  let identity = @spec.meye(n)
  let factor = @spec.msub(identity, @spec.mmul(gain, observation))
  self.covariance = @spec.madd(
    @spec.mmul(@spec.mmul(factor, self.covariance), @spec.mtrans(factor)),
    @spec.mmul(@spec.mmul(gain, self.measurement), @spec.mtrans(gain)),
  )
}

///|
pub impl @spec.Estimator for ExtendedKalman with fn state(self) {
  @spec.vclone(self.state)
}

///|
pub impl @spec.Estimator for ExtendedKalman with fn covariance(self) {
  self.covariance
}

///|
pub extend ExtendedKalman with @spec.Estimator::{
  predict,
  correct,
  state,
  covariance,
}

///|
impl @debug.Debug for ExtendedKalman with fn to_repr(self) {
  @debug.Repr::literal("ExtendedKalman(" + @spec.vto_string(self.state) + ")")
}

///|
pub extend ExtendedKalman with @debug.Debug::{to_repr}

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
/// Recursive Least Squares (`RLS`) online parameter estimator with exponential
/// forgetting factor `lambda in (0, 1]`.
pub struct Rls {
  /// Parameter estimate vector `theta` of length `p`.
  mut theta : @vec.NDArray
  /// Inverse correlation matrix `P` of shape `p x p`.
  mut cov : @vec.NDArray
  /// Exponential forgetting factor `lambda`.
  forgetting : Double
}

///|
/// Constructs an `Rls` estimator of dimension `dim` with forgetting factor
/// `forgetting` and initial diagonal covariance `initial_cov`.
pub fn Rls::new(
  dim : Int32,
  forgetting~ : Double = 0.99,
  initial_cov~ : Double = 100.0,
) -> Rls raise @spec.Refused {
  if dim <= 0 {
    raise @spec.Refused::Empty
  }
  if forgetting <= 0.0 || forgetting > 1.0 {
    raise @spec.Refused::Range(got=forgetting, low=0.0, high=1.0)
  }
  {
    theta: @spec.vzeros(dim),
    cov: @spec.mscale(@spec.meye(dim), initial_cov),
    forgetting,
  }
}

///|
/// Updates the parameter estimate from regressor `phi` and scalar target `y`.
/// Returns the a-priori prediction error `e = y - phi^T theta`.
pub fn Rls::update(self : Rls, phi : @vec.NDArray, y : Double) -> Double {
  let p_phi = @spec.mapply(self.cov, phi)
  let denom = self.forgetting + @spec.vdot(phi, p_phi)
  let gain = @spec.vscale(p_phi, 1.0 / denom)
  let err = y - @spec.vdot(phi, self.theta)
  self.theta = @spec.vaxpy(self.theta, err, gain)
  let n = @spec.vlen(phi)
  let inv_lam = 1.0 / self.forgetting
  let next_p = @spec.mzeros(n, n)
  for r in 0..<n {
    for c in 0..<n {
      let val = (
          @spec.mget(self.cov, r, c) -
          @spec.vget(gain, r) * @spec.vget(p_phi, c)
        ) *
        inv_lam
      @spec.mset(next_p, r, c, val)
    }
  }
  // Keep covariance symmetric.
  self.cov = @spec.mscale(@spec.madd(next_p, @spec.mtrans(next_p)), 0.5)
  err
}

///|
/// Current parameter estimate vector `theta`.
pub fn Rls::params(self : Rls) -> @vec.NDArray {
  @spec.vclone(self.theta)
}

///|
pub extend UnscentedConfig with @debug.Debug::{to_repr}
