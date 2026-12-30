///|
/// A linear Kalman filter for a discrete state-space plant.
pub(all) struct Kalman {
  model : @spec.StateSpace
  process : @vec.NDArray
  measurement : @vec.NDArray
  mut state : @vec.NDArray
  mut covariance : @vec.NDArray
}

///|
/// A Kalman filter for `model` with the given noise covariances and prior.
pub fn Kalman::new(
  model~ : @spec.StateSpace,
  process~ : @vec.NDArray,
  measurement~ : @vec.NDArray,
  state~ : @vec.NDArray,
  covariance~ : @vec.NDArray,
) -> Kalman raise @spec.Refused {
  let n = @spec.mrows(model.a)
  let m = @spec.mrows(model.c)
  if !model.is_discrete() {
    raise @spec.Refused::Unreachable
  }
  if @spec.vlen(state) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(state), want=n)
  }
  if @spec.mrows(covariance) != n || @spec.mcols(covariance) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(covariance), want=n)
  }
  if @spec.mrows(process) != n || @spec.mcols(process) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(process), want=n)
  }
  if @spec.mrows(measurement) != m || @spec.mcols(measurement) != m {
    raise @spec.Refused::Dimension(got=@spec.mrows(measurement), want=m)
  }
  { model, process, measurement, state: @spec.vclone(state), covariance, }
}

///|
pub impl @spec.Estimator for Kalman with fn predict(self, u, dt) {
  ignore(dt)
  self.state = @spec.vadd(
    @spec.mapply(self.model.a, self.state),
    @spec.mapply(self.model.b, u),
  )
  let propagated = @spec.mmul(
    @spec.mmul(self.model.a, self.covariance),
    @spec.mtrans(self.model.a),
  )
  self.covariance = @spec.madd(propagated, self.process)
}

///|
pub impl @spec.Estimator for Kalman with fn correct(self, z) {
  let c = self.model.c
  let ct = @spec.mtrans(c)
  let innovation = @spec.vsub(z, @spec.mapply(c, self.state))
  let s = @spec.madd(
    @spec.mmul(@spec.mmul(c, self.covariance), ct),
    self.measurement,
  )
  let gain = @spec.mtrans(@spec.msolve(s, @spec.mmul(c, self.covariance)))
  let n = @spec.vlen(self.state)
  self.state = @spec.vadd(self.state, @spec.mapply(gain, innovation))
  let identity = @spec.meye(n)
  let factor = @spec.msub(identity, @spec.mmul(gain, c))
  let left = @spec.mmul(
    @spec.mmul(factor, self.covariance),
    @spec.mtrans(factor),
  )
  let right = @spec.mmul(@spec.mmul(gain, self.measurement), @spec.mtrans(gain))
  self.covariance = @spec.madd(left, right)
}

///|
pub impl @spec.Estimator for Kalman with fn state(self) {
  @spec.vclone(self.state)
}

///|
pub impl @spec.Estimator for Kalman with fn covariance(self) {
  self.covariance
}

///|
pub extend Kalman with @spec.Estimator::{predict, correct, state, covariance}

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
