// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Forster on-manifold IMU preintegration (`ImuPreintegrator`) and Error-State
// Kalman Filter (`Eskf`) on `SE(3)` with gyro/accelerometer biases.

///|
/// Preintegrated IMU measurements between two keyframes (Forster et al., IEEE TRO 2017)
/// with first-order Jacobians w.r.t. gyro and accelerometer biases.
#derive(Debug)
pub struct ImuPreintegrator {
  /// Relative rotation increment `Delta R_{ij}`.
  mut delta_r : @lie.So3
  /// Relative velocity increment `Delta v_{ij}`.
  mut delta_v : (Double, Double, Double)
  /// Relative position increment `Delta p_{ij}`.
  mut delta_p : (Double, Double, Double)
  /// Total integration time `Delta t_{ij}`.
  mut dt_sum : Double
  /// Bias-linearization point for gyroscope.
  bg_lin : (Double, Double, Double)
  /// Bias-linearization point for accelerometer.
  ba_lin : (Double, Double, Double)
  /// First-order Jacobian `d(Delta R) / d(b_g)` (3x3 row-major).
  mut j_r_bg : @vec.NDArray
  /// First-order Jacobian `d(Delta v) / d(b_g)` (3x3 row-major).
  mut j_v_bg : @vec.NDArray
  /// First-order Jacobian `d(Delta v) / d(b_a)` (3x3 row-major).
  mut j_v_ba : @vec.NDArray
  /// First-order Jacobian `d(Delta p) / d(b_g)` (3x3 row-major).
  mut j_p_bg : @vec.NDArray
  /// First-order Jacobian `d(Delta p) / d(b_a)` (3x3 row-major).
  mut j_p_ba : @vec.NDArray
}

///|
/// Constructs a fresh `ImuPreintegrator` anchored at bias `(bg, ba)`.
pub fn ImuPreintegrator::new(
  bg~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
  ba~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
) -> ImuPreintegrator {
  {
    delta_r: @lie.So3::identity(),
    delta_v: (0.0, 0.0, 0.0),
    delta_p: (0.0, 0.0, 0.0),
    dt_sum: 0.0,
    bg_lin: bg,
    ba_lin: ba,
    j_r_bg: @spec.mzeros(3, 3),
    j_v_bg: @spec.mzeros(3, 3),
    j_v_ba: @spec.mzeros(3, 3),
    j_p_bg: @spec.mzeros(3, 3),
    j_p_ba: @spec.mzeros(3, 3),
  }
}

///|
/// Builds a 3x3 skew-symmetric matrix.
fn eskf_skew(x : Double, y : Double, z : Double) -> @vec.NDArray {
  @spec.mof([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
}

///|
/// Converts `@lie.So3::matrix()` to a 3x3 `@vec.NDArray`.
fn so3_mat(r : @lie.So3) -> @vec.NDArray {
  let m = r.matrix()
  @spec.mfrom_fixed(3, 3, FixedArray::makei(9, fn(i) { m[i] }))
}

///|
/// Integrates one raw IMU sample `(gyro, accel, dt)` into the preintegrated deltas
/// and propagates first-order bias Jacobians.
pub fn ImuPreintegrator::integrate(
  self : ImuPreintegrator,
  gyro : (Double, Double, Double),
  accel : (Double, Double, Double),
  dt : Double,
) -> Unit {
  if dt <= 0.0 {
    return
  }
  let wx = gyro.0 - self.bg_lin.0
  let wy = gyro.1 - self.bg_lin.1
  let wz = gyro.2 - self.bg_lin.2
  let ax = accel.0 - self.ba_lin.0
  let ay = accel.1 - self.ba_lin.1
  let az = accel.2 - self.ba_lin.2
  let dtheta = (wx * dt, wy * dt, wz * dt)
  let d_r = @lie.So3::exp(dtheta.0, dtheta.1, dtheta.2)
  let d_r_t = @spec.mtrans(so3_mat(d_r))
  let r_mat = so3_mat(self.delta_r)
  let a_skew = eskf_skew(ax, ay, az)
  let jr_arr = @lie.So3::right_jac(dtheta.0, dtheta.1, dtheta.2)
  let jr = @spec.mfrom_fixed(3, 3, FixedArray::makei(9, fn(i) { jr_arr[i] }))
  // Update position & velocity Jacobians using previous delta_r
  let r_askew_jbg = @spec.mmul(@spec.mmul(r_mat, a_skew), self.j_r_bg)
  let dt2 = 0.5 * dt * dt
  self.j_p_bg = @spec.msub(
    @spec.madd(self.j_p_bg, @spec.mscale(self.j_v_bg, dt)),
    @spec.mscale(r_askew_jbg, dt2),
  )
  self.j_p_ba = @spec.msub(
    @spec.madd(self.j_p_ba, @spec.mscale(self.j_v_ba, dt)),
    @spec.mscale(r_mat, dt2),
  )
  self.j_v_bg = @spec.msub(self.j_v_bg, @spec.mscale(r_askew_jbg, dt))
  self.j_v_ba = @spec.msub(self.j_v_ba, @spec.mscale(r_mat, dt))
  self.j_r_bg = @spec.msub(@spec.mmul(d_r_t, self.j_r_bg), @spec.mscale(jr, dt))
  // Update nominal preintegrated increments
  let a_world = self.delta_r.act(ax, ay, az)
  self.delta_p = (
    self.delta_p.0 + self.delta_v.0 * dt + a_world.0 * dt2,
    self.delta_p.1 + self.delta_v.1 * dt + a_world.1 * dt2,
    self.delta_p.2 + self.delta_v.2 * dt + a_world.2 * dt2,
  )
  self.delta_v = (
    self.delta_v.0 + a_world.0 * dt,
    self.delta_v.1 + a_world.1 * dt,
    self.delta_v.2 + a_world.2 * dt,
  )
  self.delta_r = self.delta_r.compose(d_r)
  self.dt_sum = self.dt_sum + dt
}

///|
/// Bias-corrected `(Delta R, Delta v, Delta p)` at updated bias `(bg, ba)`
/// using first-order Taylor expansion without re-integrating raw IMU frames.
pub fn ImuPreintegrator::corrected(
  self : ImuPreintegrator,
  bg : (Double, Double, Double),
  ba : (Double, Double, Double),
) -> (@lie.So3, (Double, Double, Double), (Double, Double, Double)) {
  let dbg = @spec.vof([
    bg.0 - self.bg_lin.0,
    bg.1 - self.bg_lin.1,
    bg.2 - self.bg_lin.2,
  ])
  let dba = @spec.vof([
    ba.0 - self.ba_lin.0,
    ba.1 - self.ba_lin.1,
    ba.2 - self.ba_lin.2,
  ])
  let dr_vec = @spec.mapply(self.j_r_bg, dbg)
  let dv_vec = @spec.vadd(
    @spec.mapply(self.j_v_bg, dbg),
    @spec.mapply(self.j_v_ba, dba),
  )
  let dp_vec = @spec.vadd(
    @spec.mapply(self.j_p_bg, dbg),
    @spec.mapply(self.j_p_ba, dba),
  )
  let r_corr = self.delta_r.compose(
    @lie.So3::exp(
      @spec.vget(dr_vec, 0),
      @spec.vget(dr_vec, 1),
      @spec.vget(dr_vec, 2),
    ),
  )
  let v_corr = (
    self.delta_v.0 + @spec.vget(dv_vec, 0),
    self.delta_v.1 + @spec.vget(dv_vec, 1),
    self.delta_v.2 + @spec.vget(dv_vec, 2),
  )
  let p_corr = (
    self.delta_p.0 + @spec.vget(dp_vec, 0),
    self.delta_p.1 + @spec.vget(dp_vec, 1),
    self.delta_p.2 + @spec.vget(dp_vec, 2),
  )
  (r_corr, v_corr, p_corr)
}

///|
/// 6-DoF Error-State Kalman Filter (`ESKF`) on `SE(3)` tangent space.
pub struct Eskf {
  /// Nominal pose `T` in `SE(3)`.
  mut pose : @lie.Se3
  /// 6x6 error-state covariance `[dp, dtheta]`.
  mut cov : @vec.NDArray
}

///|
/// Creates an `Eskf` initialized at `pose` with 6x6 covariance `cov`.
pub fn Eskf::new(pose : @lie.Se3, cov : @vec.NDArray) -> Eskf {
  { pose, cov: @spec.vclone(cov), }
}

///|
/// Injects a 6D tangent error correction `delta = [rho, phi]` into the nominal
/// `SE(3)` pose and resets the covariance with the right-Jacobian correction `G`.
pub fn Eskf::inject(self : Eskf, delta : @vec.NDArray) -> Unit {
  let d = @lie.Se3::exp(
    @spec.vget(delta, 0),
    @spec.vget(delta, 1),
    @spec.vget(delta, 2),
    @spec.vget(delta, 3),
    @spec.vget(delta, 4),
    @spec.vget(delta, 5),
  )
  self.pose = self.pose.compose(d)
  let g = @spec.meye(6)
  let half_skew = @spec.mscale(
    eskf_skew(@spec.vget(delta, 3), @spec.vget(delta, 4), @spec.vget(delta, 5)),
    -0.5,
  )
  for r in 0..<3 {
    for c in 0..<3 {
      @spec.madd_to(g, 3 + r, 3 + c, @spec.mget(half_skew, r, c))
    }
  }
  self.cov = @spec.mmul(@spec.mmul(g, self.cov), @spec.mtrans(g))
}

///|
/// Propagates the nominal pose by a twist increment `xi` and updates `cov`.
pub fn Eskf::predict(
  self : Eskf,
  twist_dt : @vec.NDArray,
  q_noise : @vec.NDArray,
) -> Unit {
  let dx = @lie.Se3::exp(
    @spec.vget(twist_dt, 0),
    @spec.vget(twist_dt, 1),
    @spec.vget(twist_dt, 2),
    @spec.vget(twist_dt, 3),
    @spec.vget(twist_dt, 4),
    @spec.vget(twist_dt, 5),
  )
  self.pose = self.pose.compose(dx)
  let ad = dx.inverse().adjoint()
  let f = @spec.mfrom_fixed(6, 6, FixedArray::makei(36, fn(i) { ad[i] }))
  self.cov = @spec.madd(
    @spec.mmul(@spec.mmul(f, self.cov), @spec.mtrans(f)),
    q_noise,
  )
}

///|
/// Applies a direct `SE(3)` pose measurement `z_pose` with 6x6 noise `r_noise`.
pub fn Eskf::correct_pose(
  self : Eskf,
  z_pose : @lie.Se3,
  r_noise : @vec.NDArray,
) -> Unit raise @spec.Refused {
  let (rx, ry, rz, wx, wy, wz) = self.pose.inverse().compose(z_pose).log()
  let innov = @spec.vof([rx, ry, rz, wx, wy, wz])
  let s = @spec.madd(self.cov, r_noise)
  let k = @spec.mtrans(@spec.msolve(s, self.cov))
  let delta = @spec.mapply(k, innov)
  let ik = @spec.msub(@spec.meye(6), k)
  // Joseph form keeps covariance symmetric positive semi-definite.
  self.cov = @spec.madd(
    @spec.mmul(@spec.mmul(ik, self.cov), @spec.mtrans(ik)),
    @spec.mmul(@spec.mmul(k, r_noise), @spec.mtrans(k)),
  )
  self.inject(delta)
}
