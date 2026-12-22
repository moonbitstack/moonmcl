///|
/// The step the numerical Jacobians use, in the units of the state.
pub let jacobian_step : Double = 1.0e-6

///|
/// A plant: how the state moves under an input, and what a sensor sees.
pub(open) trait Model {
  ///|
  /// The state after `dt` seconds from `x` under the held input `u`.
  fn step(Self, x : @vec.NDArray, u : @vec.NDArray, dt : Double) -> @vec.NDArray

  ///|
  /// The measurement a sensor produces for the state `x`.
  fn observe(Self, x : @vec.NDArray) -> @vec.NDArray

  ///|
  /// `d step / d x`, an `n x n` matrix for an `n`-state.
  fn step_jacobian(Self, x : @vec.NDArray, u : @vec.NDArray, dt : Double) -> @vec.NDArray = _

  ///|
  /// `d observe / d x`, an `m x n` matrix for an `n`-state and an `m`-output.
  fn observe_jacobian(Self, x : @vec.NDArray) -> @vec.NDArray = _
}

///|
/// The default state Jacobian: a central difference of `step`.
impl Model with fn step_jacobian(self, x, u, dt) {
  let n = vlen(x)
  let jac = mzeros(n, n)
  for j in 0..<n {
    let bump = vzeros(n)
    vset(bump, j, jacobian_step)
    let plus = self.step(vadd(x, bump), u, dt)
    let minus = self.step(vsub(x, bump), u, dt)
    for i in 0..<n {
      mset(jac, i, j, (vget(plus, i) - vget(minus, i)) / (2.0 * jacobian_step))
    }
  }
  jac
}

///|
/// The default measurement Jacobian: a central difference of `observe`.
impl Model with fn observe_jacobian(self, x) {
  let n = vlen(x)
  let m = vlen(self.observe(x))
  let jac = mzeros(m, n)
  for j in 0..<n {
    let bump = vzeros(n)
    vset(bump, j, jacobian_step)
    let plus = self.observe(vadd(x, bump))
    let minus = self.observe(vsub(x, bump))
    for i in 0..<m {
      mset(jac, i, j, (vget(plus, i) - vget(minus, i)) / (2.0 * jacobian_step))
    }
  }
  jac
}
