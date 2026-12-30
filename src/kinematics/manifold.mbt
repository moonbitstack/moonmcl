// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// `manif`-style Lie group tangent-space analytical Jacobians, closed-form
// inverse Jacobians (with small-angle Taylor series), and covariance
// propagation built on top of `@moonmath/lie`.

///|
/// Open manifold contract for tangent-space optimization and ESKF estimation.
pub(open) trait Manifold {
  /// Dimension of the local tangent vector space.
  fn tangent_dim(Self) -> Int32
  /// Right-plus retraction `X (+) delta`.
  fn boxplus(Self, @vec.NDArray) -> Self
  /// Right-minus local difference `Y (-) X`.
  fn boxminus(Self, Self) -> @vec.NDArray
}

///|
pub impl Manifold for @lie.So2 with fn tangent_dim(_self) {
  1
}

///|
pub impl Manifold for @lie.So2 with fn boxplus(self, delta) {
  self.compose(@lie.So2::exp(@spec.vget(delta, 0)))
}

///|
pub impl Manifold for @lie.So2 with fn boxminus(self, other) {
  @spec.vof([other.inverse().compose(self).log()])
}

///|
pub impl Manifold for @lie.Se2 with fn tangent_dim(_self) {
  3
}

///|
pub impl Manifold for @lie.Se2 with fn boxplus(self, delta) {
  self.compose(
    @lie.Se2::exp(
      @spec.vget(delta, 0),
      @spec.vget(delta, 1),
      @spec.vget(delta, 2),
    ),
  )
}

///|
pub impl Manifold for @lie.Se2 with fn boxminus(self, other) {
  let (vx, vy, th) = other.inverse().compose(self).log()
  @spec.vof([vx, vy, th])
}

///|
pub impl Manifold for @lie.So3 with fn tangent_dim(_self) {
  3
}

///|
pub impl Manifold for @lie.So3 with fn boxplus(self, delta) {
  self.compose(
    @lie.So3::exp(
      @spec.vget(delta, 0),
      @spec.vget(delta, 1),
      @spec.vget(delta, 2),
    ),
  )
}

///|
pub impl Manifold for @lie.So3 with fn boxminus(self, other) {
  let (wx, wy, wz) = other.inverse().compose(self).log()
  @spec.vof([wx, wy, wz])
}

///|
pub impl Manifold for @lie.Se3 with fn tangent_dim(_self) {
  6
}

///|
pub impl Manifold for @lie.Se3 with fn boxplus(self, delta) {
  self.compose(
    @lie.Se3::exp(
      @spec.vget(delta, 0),
      @spec.vget(delta, 1),
      @spec.vget(delta, 2),
      @spec.vget(delta, 3),
      @spec.vget(delta, 4),
      @spec.vget(delta, 5),
    ),
  )
}

///|
pub impl Manifold for @lie.Se3 with fn boxminus(self, other) {
  let (vx, vy, vz, wx, wy, wz) = other.inverse().compose(self).log()
  @spec.vof([vx, vy, vz, wx, wy, wz])
}

///|
/// Builds the 3x3 skew-symmetric matrix `[w]_x`.
fn skew3(wx : Double, wy : Double, wz : Double) -> @vec.NDArray {
  @spec.mof([[0.0, -wz, wy], [wz, 0.0, -wx], [-wy, wx, 0.0]])
}

///|
/// Closed-form inverse left Jacobian `J_l^{-1}(w)` on `SO(3)`.
/// Uses a second-order Taylor series near `||w|| == 0` to avoid `0/0`.
pub fn so3_left_jac_inv(wx : Double, wy : Double, wz : Double) -> @vec.NDArray {
  let th2 = wx * wx + wy * wy + wz * wz
  let th = th2.sqrt()
  let k = skew3(wx, wy, wz)
  let k2 = @spec.mmul(k, k)
  let c = if th < 1.0e-5 {
    1.0 / 12.0 + th2 / 720.0
  } else {
    let half = 0.5 * th
    1.0 / th2 - half * @math.cos(half) / (th2 * @math.sin(half))
  }
  @spec.madd(
    @spec.msub(@spec.meye(3), @spec.mscale(k, 0.5)),
    @spec.mscale(k2, c),
  )
}

///|
/// Closed-form inverse right Jacobian `J_r^{-1}(w) = J_l^{-1}(-w)` on `SO(3)`.
pub fn so3_right_jac_inv(wx : Double, wy : Double, wz : Double) -> @vec.NDArray {
  so3_left_jac_inv(-wx, -wy, -wz)
}

///|
/// Closed-form right Jacobian `J_r(w)` on `SO(3)` as a 3x3 `@vec.NDArray`.
pub fn so3_right_jac(wx : Double, wy : Double, wz : Double) -> @vec.NDArray {
  let arr = @lie.So3::right_jac(wx, wy, wz)
  @spec.mfrom_fixed(3, 3, FixedArray::makei(9, fn(i) { arr[i] }))
}

///|
/// Closed-form left Jacobian `J_l(w)` on `SO(3)` as a 3x3 `@vec.NDArray`.
pub fn so3_left_jac(wx : Double, wy : Double, wz : Double) -> @vec.NDArray {
  let arr = @lie.So3::left_jac(wx, wy, wz)
  @spec.mfrom_fixed(3, 3, FixedArray::makei(9, fn(i) { arr[i] }))
}

///|
/// Analytical right Jacobian of `SE(3)` composition `Z = X * Y`:
/// returns `(dZ/dX, dZ/dY)` each of size `6x6`, where `dZ/dX = Ad(Y^{-1})` and `dZ/dY = I`.
pub fn se3_compose_jac(
  _x : @lie.Se3,
  y : @lie.Se3,
) -> (@vec.NDArray, @vec.NDArray) {
  let ad = y.inverse().adjoint()
  let j_x = @spec.mfrom_fixed(6, 6, FixedArray::makei(36, fn(i) { ad[i] }))
  (j_x, @spec.meye(6))
}

///|
/// Analytical right Jacobian of `SE(3)` inversion `Y = X^{-1}`: `dY/dX = -Ad(X)`.
pub fn se3_inverse_jac(x : @lie.Se3) -> @vec.NDArray {
  let ad = x.adjoint()
  @spec.mfrom_fixed(6, 6, FixedArray::makei(36, fn(i) { -ad[i] }))
}

///|
/// Analytical Jacobian of `SE(3)` point action `q = X * p` with respect to
/// right-perturbation tangent `delta = [rho, phi]` (3x6 matrix `[R, -R [p]_x]`).
pub fn se3_act_jac(x : @lie.Se3, p : (Double, Double, Double)) -> @vec.NDArray {
  let rm = x.rotation().matrix()
  let r_mat = @spec.mfrom_fixed(3, 3, FixedArray::makei(9, fn(i) { rm[i] }))
  let px = skew3(p.0, p.1, p.2)
  let neg_r_px = @spec.mscale(@spec.mmul(r_mat, px), -1.0)
  @spec.maugment(r_mat, neg_r_px)
}

///|
/// Propagates tangent-space covariance through a linearized map `J`:
/// `cov_out = J * cov_in * J^T + process_cov`.
pub fn propagate_covariance(
  jac : @vec.NDArray,
  cov_in : @vec.NDArray,
  process_cov : @vec.NDArray,
) -> @vec.NDArray {
  @spec.madd(
    @spec.mmul(@spec.mmul(jac, cov_in), @spec.mtrans(jac)),
    process_cov,
  )
}
