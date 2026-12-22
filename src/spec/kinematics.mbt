///|
/// A mechanism: joint values to a task-space pose, and back.
///
/// Both spaces are plain 1D `NDArray` vectors so that one contract covers a
/// two-wheel base and a six-axis arm.
pub(open) trait Kinematics {
  ///|
  /// The task-space pose for the joint values `q`.
  fn forward(Self, q : @vec.NDArray) -> @vec.NDArray

  ///|
  /// The joint values that reach the pose `x`. `seed` starts an iterative
  /// solve; without it the model picks its own starting point.
  fn inverse(Self, x : @vec.NDArray, seed? : @vec.NDArray) -> @vec.NDArray raise Refused

  ///|
  /// `d forward / d q`, the task-space rows by the joint columns.
  fn jacobian(Self, q : @vec.NDArray) -> @vec.NDArray = _
}

///|
/// The default Jacobian: a central difference of `forward`.
impl Kinematics with fn jacobian(self, q) {
  let n = vlen(q)
  let rows = vlen(self.forward(q))
  let jac = mzeros(rows, n)
  for j in 0..<n {
    let bump = vzeros(n)
    vset(bump, j, jacobian_step)
    let plus = self.forward(vadd(q, bump))
    let minus = self.forward(vsub(q, bump))
    for i in 0..<rows {
      mset(jac, i, j, (vget(plus, i) - vget(minus, i)) / (2.0 * jacobian_step))
    }
  }
  jac
}
