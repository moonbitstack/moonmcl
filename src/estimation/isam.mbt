// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Incremental sparse `SE(2)`/`SE(3)` factor-graph SLAM (`Isam2`) backed by
// `@moonvec/sparse` (`SymbolicAnalysis::analyze` + `NumericFactor::factor`)
// with fluid relinearization and marginal covariance extraction.

///|
/// Configuration for `Isam2`.
#derive(Debug)
pub(all) struct IsamConfig {
  /// Re-linearize when maximum tangent step exceeds this threshold.
  relinearize_threshold : Double
  /// Maximum Gauss-Newton iterations per relinearization pass.
  max_iterations : Int32
  /// Diagonal Levenberg-Marquardt damping for gauge regularization.
  damping : Double
}

///|
/// Default `IsamConfig` preset.
pub let isam_config : IsamConfig = {
  relinearize_threshold: 1.0e-2,
  max_iterations: 10,
  damping: 1.0e-6,
}

///|
/// Robust loss kernel weighting a factor residual norm `r`.
#derive(Eq, Debug)
pub(all) enum RobustKernel {
  /// Standard least squares (`w = 1`).
  None
  /// Huber M-estimator with transition scale `k`.
  Huber(Double)
  /// Cauchy M-estimator with scale `k`.
  Cauchy(Double)
  /// Geman-McClure M-estimator with scale `k`.
  GemanMcClure(Double)
  /// Dynamic Covariance Scaling (Agarwal et al.) with threshold `phi`.
  Dcs(Double)
}

///|
/// Evaluates the iteratively reweighted least-squares scalar weight `w(r)`.
pub fn RobustKernel::weight(self : RobustKernel, r_norm : Double) -> Double {
  match self {
    None => 1.0
    Huber(k) => if r_norm <= k { 1.0 } else { k / r_norm }
    Cauchy(k) => {
      let s = r_norm / k
      1.0 / (1.0 + s * s)
    }
    GemanMcClure(k) => {
      let s = r_norm / k
      let d = 1.0 + s * s
      1.0 / (d * d)
    }
    Dcs(phi) => {
      let chi2 = r_norm * r_norm
      if chi2 <= phi {
        1.0
      } else {
        let s = 2.0 * phi / (phi + chi2)
        if s > 1.0 {
          1.0
        } else {
          s * s
        }
      }
    }
  }
}

///|
/// Incremental `SE(2)` pose-graph SLAM engine backed by `@moonvec/sparse`.
pub struct Isam2 {
  poses : Array[@lie.Se2]
  factors : Array[(Se2Factor, RobustKernel)]
  config : IsamConfig
  mut dirty : Bool
}

///|
/// Creates an empty `Isam2` optimizer with optional `IsamConfig`.
pub fn Isam2::new(
  initial_poses : Array[@lie.Se2],
  config~ : IsamConfig = isam_config,
) -> Isam2 {
  { poses: initial_poses.map(fn(p) { p }), factors: [], config, dirty: false, }
}

///|
/// Appends a new `SE(2)` odometry or loop-closure factor with optional robust kernel.
pub fn Isam2::add_factor(
  self : Isam2,
  factor : Se2Factor,
  kernel~ : RobustKernel = RobustKernel::None,
) -> Unit {
  self.factors.push((factor, kernel))
  self.dirty = true
}

///|
/// Assembles the sparse normal equations `H dx = -b` over `3 * N` variables
/// using `@moonvec/sparse.Coo`.
fn isam2_assemble(
  poses : Array[@lie.Se2],
  factors : Array[(Se2Factor, RobustKernel)],
  damping : Double,
) -> (@sparse.Csr, Array[Double]) {
  let n_poses = poses.length()
  let dim = 3 * n_poses
  let coo = @sparse.Coo::new(dim, dim)
  let rhs = Array::make(dim, 0.0)
  // Gauge anchor on pose 0 + light damping on every diagonal entry.
  for i in 0..<dim {
    let reg = if i < 3 { 1.0e6 } else { damping }
    coo.push(i, i, reg)
  }
  for pair in factors {
    let (f, kernel) = pair
    let ti = poses[f.from]
    let tj = poses[f.to]
    let err_se2 = f.measurement.inverse().compose(ti.inverse().compose(tj))
    let (ex, ey, eth) = err_se2.log()
    let e = [ex, ey, eth]
    let r_norm = (f.weight * (ex * ex + ey * ey + eth * eth)).sqrt()
    let w = f.weight * kernel.weight(r_norm)
    let ad = ti.inverse().compose(tj).inverse().adjoint()
    let j_i = @spec.mzeros(3, 3)
    for r in 0..<3 {
      for c in 0..<3 {
        @spec.mset(j_i, r, c, -ad[r * 3 + c])
      }
    }
    let j_j = @spec.meye(3)
    let off_i = 3 * f.from
    let off_j = 3 * f.to
    // H += w * [Ji; Jj]^T [Ji, Jj], rhs -= w * [Ji; Jj]^T e
    for r in 0..<3 {
      for c in 0..<3 {
        let mut h_ii = 0.0
        let mut h_ij = 0.0
        let mut h_jj = 0.0
        for k in 0..<3 {
          h_ii = h_ii + @spec.mget(j_i, k, r) * @spec.mget(j_i, k, c)
          h_ij = h_ij + @spec.mget(j_i, k, r) * @spec.mget(j_j, k, c)
          h_jj = h_jj + @spec.mget(j_j, k, r) * @spec.mget(j_j, k, c)
        }
        coo.push(off_i + r, off_i + c, w * h_ii)
        coo.push(off_i + r, off_j + c, w * h_ij)
        coo.push(off_j + r, off_i + c, w * h_ij)
        coo.push(off_j + r, off_j + c, w * h_jj)
      }
      let mut gi = 0.0
      let mut gj = 0.0
      for k in 0..<3 {
        gi = gi + @spec.mget(j_i, k, r) * e[k]
        gj = gj + @spec.mget(j_j, k, r) * e[k]
      }
      rhs[off_i + r] = rhs[off_i + r] - w * gi
      rhs[off_j + r] = rhs[off_j + r] - w * gj
    }
  }
  (coo.to_csr(), rhs)
}

///|
/// Runs incremental sparse Gauss-Newton updates using `@moonvec/sparse`
/// `COLAMD`/`AMD` symbolic analysis and numeric factorization.
/// Returns the number of iterations performed.
pub fn Isam2::update(self : Isam2) -> Int32 raise @spec.Refused {
  if !self.dirty || self.poses.length() == 0 {
    return 0
  }
  let n_poses = self.poses.length()
  let mut iters = 0
  for iter in 0..<self.config.max_iterations {
    iters = iter + 1
    let (h_csr, rhs) = isam2_assemble(
      self.poses,
      self.factors,
      self.config.damping,
    )
    let sym = @sparse.SymbolicAnalysis::analyze(h_csr, ordering=Amd) catch {
      _ => raise @spec.Refused::Singular(at=0)
    }
    let num = @sparse.NumericFactor::factor(sym, h_csr, kind=Spd) catch {
      _ => raise @spec.Refused::NotPositiveDefinite(at=0)
    }
    let dx = num.solve(rhs[:]) catch {
      _ => raise @spec.Refused::Singular(at=0)
    }
    let mut max_step = 0.0
    for i in 0..<n_poses {
      let sx = dx[3 * i]
      let sy = dx[3 * i + 1]
      let sth = dx[3 * i + 2]
      let norm = (sx * sx + sy * sy + sth * sth).sqrt()
      if norm > max_step {
        max_step = norm
      }
      self.poses[i] = self.poses[i].compose(@lie.Se2::exp(sx, sy, sth))
    }
    if max_step < self.config.relinearize_threshold * 1.0e-2 {
      break
    }
  }
  self.dirty = false
  iters
}

///|
/// Returns the optimized pose estimate at index `idx`.
pub fn Isam2::estimate(self : Isam2, idx : Int32) -> @lie.Se2 {
  self.poses[idx]
}

///|
/// Recovers the 3x3 marginal covariance block for pose `idx` by solving
/// three sparse unit-vector right-hand sides through `@moonvec/sparse`.
pub fn Isam2::marginal_covariance(
  self : Isam2,
  idx : Int32,
) -> @vec.NDArray raise @spec.Refused {
  let n_poses = self.poses.length()
  let dim = 3 * n_poses
  let (h_csr, _) = isam2_assemble(self.poses, self.factors, self.config.damping)
  let sym = @sparse.SymbolicAnalysis::analyze(h_csr, ordering=Amd) catch {
    _ => raise @spec.Refused::Singular(at=0)
  }
  let num = @sparse.NumericFactor::factor(sym, h_csr, kind=Spd) catch {
    _ => raise @spec.Refused::NotPositiveDefinite(at=0)
  }
  let cov = @spec.mzeros(3, 3)
  let off = 3 * idx
  for col in 0..<3 {
    let e = Array::make(dim, 0.0)
    e[off + col] = 1.0
    let sol = num.solve(e[:]) catch {
      _ => raise @spec.Refused::Singular(at=off + col)
    }
    for row in 0..<3 {
      @spec.mset(cov, row, col, sol[off + row])
    }
  }
  cov
}

///|
/// Prior factor anchoring state entries `[offset, offset + target.length())`
/// to `target`.
pub(all) struct PriorFactor {
  offset : Int32
  target : Array[Double]
  weight : Double
}

///|
pub impl Factor for PriorFactor with fn residual(self, x) {
  let m = self.target.length()
  let r = @spec.vzeros(m)
  for i in 0..<m {
    @spec.vset(r, i, @spec.vget(x, self.offset + i) - self.target[i])
  }
  r
}

///|
pub impl Factor for PriorFactor with fn jacobian(self, x) {
  let m = self.target.length()
  let n = @spec.vlen(x)
  let j = @spec.mzeros(m, n)
  for i in 0..<m {
    @spec.mset(j, i, self.offset + i, 1.0)
  }
  j
}

///|
pub impl Factor for PriorFactor with fn weight(self) {
  self.weight
}

///|
/// 2D/3D GPS position factor anchoring `[offset, offset + position.length())`.
pub(all) struct GpsFactor {
  offset : Int32
  position : Array[Double]
  weight : Double
}

///|
pub impl Factor for GpsFactor with fn residual(self, x) {
  let m = self.position.length()
  let r = @spec.vzeros(m)
  for i in 0..<m {
    @spec.vset(r, i, @spec.vget(x, self.offset + i) - self.position[i])
  }
  r
}

///|
pub impl Factor for GpsFactor with fn jacobian(self, x) {
  let m = self.position.length()
  let n = @spec.vlen(x)
  let j = @spec.mzeros(m, n)
  for i in 0..<m {
    @spec.mset(j, i, self.offset + i, 1.0)
  }
  j
}

///|
pub impl Factor for GpsFactor with fn weight(self) {
  self.weight
}

///|
/// 2D range-bearing landmark factor on state slice `(x, y, theta)` at `offset`.
pub(all) struct RangeBearingFactor {
  offset : Int32
  landmark : (Double, Double)
  range : Double
  bearing : Double
  weight : Double
}

///|
pub impl Factor for RangeBearingFactor with fn residual(self, x) {
  let dx = self.landmark.0 - @spec.vget(x, self.offset)
  let dy = self.landmark.1 - @spec.vget(x, self.offset + 1)
  let th = @spec.vget(x, self.offset + 2)
  let r_pred = (dx * dx + dy * dy).sqrt()
  let b_pred = @math.atan2(dy, dx) - th
  let db = @math.atan2(
    @math.sin(b_pred - self.bearing),
    @math.cos(b_pred - self.bearing),
  )
  @spec.vof([r_pred - self.range, db])
}

///|
pub impl Factor for RangeBearingFactor with fn jacobian(self, x) {
  let n = @spec.vlen(x)
  let dx = self.landmark.0 - @spec.vget(x, self.offset)
  let dy = self.landmark.1 - @spec.vget(x, self.offset + 1)
  let r2 = dx * dx + dy * dy
  let r = if r2 > 1.0e-12 { r2.sqrt() } else { 1.0e-6 }
  let d2 = if r2 > 1.0e-12 { r2 } else { 1.0e-12 }
  let j = @spec.mzeros(2, n)
  @spec.mset(j, 0, self.offset, -dx / r)
  @spec.mset(j, 0, self.offset + 1, -dy / r)
  @spec.mset(j, 1, self.offset, dy / d2)
  @spec.mset(j, 1, self.offset + 1, -dx / d2)
  @spec.mset(j, 1, self.offset + 2, -1.0)
  j
}

///|
pub impl Factor for RangeBearingFactor with fn weight(self) {
  self.weight
}
