// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Adaptive online estimation: Recursive Least Squares (`Rls`) with exponential
// forgetting and covariance resetting, plus online ARX `SystemId`.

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
/// Resets the covariance matrix to `scale * I` to track abrupt parameter jumps.
pub fn Rls::reset_covariance(self : Rls, scale~ : Double = 100.0) -> Unit {
  let n = @spec.vlen(self.theta)
  self.cov = @spec.mscale(@spec.meye(n), scale)
}

///|
/// Current parameter estimate vector `theta`.
pub fn Rls::params(self : Rls) -> @vec.NDArray {
  @spec.vclone(self.theta)
}

///|
/// Online discrete ARX system identifier backed by `Rls`:
/// `y_k = sum_{i=1..na} a_i y_{k-i} + sum_{j=1..nb} b_j u_{k-j}`.
pub struct SystemId {
  na : Int32
  nb : Int32
  rls : Rls
  y_hist : Array[Double]
  u_hist : Array[Double]
}

///|
/// Constructs an online ARX `SystemId` with `na` autoregressive output lags
/// and `nb` exogenous input lags.
pub fn SystemId::new(
  na : Int32,
  nb : Int32,
  forgetting~ : Double = 0.98,
  initial_cov~ : Double = 100.0,
) -> SystemId raise @spec.Refused {
  if na < 0 || nb < 0 || na + nb <= 0 {
    raise @spec.Refused::Empty
  }
  {
    na,
    nb,
    rls: Rls::new(na + nb, forgetting~, initial_cov~),
    y_hist: Array::make(na, 0.0),
    u_hist: Array::make(nb, 0.0),
  }
}

///|
/// Feeds one `(input, output)` sample pair and returns the one-step prediction
/// error before the parameter update.
pub fn SystemId::update(
  self : SystemId,
  input : Double,
  output : Double,
) -> Double {
  let dim = self.na + self.nb
  let phi = @spec.vzeros(dim)
  for i in 0..<self.na {
    @spec.vset(phi, i, self.y_hist[i])
  }
  for j in 0..<self.nb {
    @spec.vset(phi, self.na + j, self.u_hist[j])
  }
  let err = self.rls.update(phi, output)
  if self.na > 0 {
    let mut i = self.na - 1
    while i > 0 {
      self.y_hist[i] = self.y_hist[i - 1]
      i = i - 1
    }
    self.y_hist[0] = output
  }
  if self.nb > 0 {
    let mut j = self.nb - 1
    while j > 0 {
      self.u_hist[j] = self.u_hist[j - 1]
      j = j - 1
    }
    self.u_hist[0] = input
  }
  err
}

///|
/// Returns the estimated ARX coefficient vector `[a_1..a_na, b_1..b_nb]`.
pub fn SystemId::params(self : SystemId) -> @vec.NDArray {
  self.rls.params()
}
