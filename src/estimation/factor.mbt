// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Covariance square root helper, open `Factor` trait, and sparse SE(2)/SE(3)
// Lie-group pose-graph factor optimization via `@moonvec/sparse` AMD + SPD
// Cholesky with optional robust loss kernels.

///|
/// Open contract for a nonlinear residual factor over a vector state `x`.
pub(open) trait Factor {
  /// Evaluates the residual vector `r(x)`.
  fn residual(Self, @vec.NDArray) -> @vec.NDArray
  /// Evaluates the Jacobian `dr / dx`.
  fn jacobian(Self, @vec.NDArray) -> @vec.NDArray
  /// Scalar information weight applied to the factor.
  fn weight(Self) -> Double
}

///|
/// Lower triangular square root of `covariance`, or its diagonal when the
/// matrix is not strictly positive definite.
fn matrix_sqrt(covariance : @vec.NDArray) -> @vec.NDArray {
  let n = @spec.mrows(covariance)
  let jitter = @spec.mscale(@spec.meye(n), 1.0e-12)
  @spec.mcholesky(@spec.madd(covariance, jitter)) catch {
    _ => {
      let diagonal = @spec.vzeros(n)
      for i in 0..<n {
        let value = @spec.mget(covariance, i, i)
        @spec.vset(diagonal, i, if value > 0.0 { value.sqrt() } else { 0.0 })
      }
      @spec.mdiag(diagonal)
    }
  }
}

///|
/// Relative pose constraint between pose node `i` and node `j` on `SE(2)`.
pub(all) struct Se2Factor {
  from : Int32
  to : Int32
  measurement : @lie.Se2
  weight : Double
}

///|
/// Solves an `SE(2)` pose graph with node `0` anchored using `@moonvec/sparse`
/// AMD ordering and SPD Cholesky factorization on the `se(2)` tangent space.
pub fn solve_se2_graph(
  poses : Array[@lie.Se2],
  factors : Array[Se2Factor],
  iterations~ : Int32 = 25,
  damping~ : Double = 1.0e-6,
) -> Array[@lie.Se2] raise @spec.Refused {
  solve_se2_graph_robust(
    poses,
    factors,
    kernel=RobustKernel::None,
    iterations~,
    damping~,
  )
}

///|
/// Solves an `SE(2)` pose graph with node `0` anchored using `@moonvec/sparse`
/// AMD/SPD Cholesky and an IRLS `RobustKernel` (e.g. `Huber`/`Cauchy`/`Dcs`).
pub fn solve_se2_graph_robust(
  poses : Array[@lie.Se2],
  factors : Array[Se2Factor],
  kernel~ : RobustKernel = RobustKernel::None,
  iterations~ : Int32 = 25,
  damping~ : Double = 1.0e-6,
) -> Array[@lie.Se2] raise @spec.Refused {
  let n = poses.length()
  if n == 0 {
    raise @spec.Refused::Empty
  }
  let cur = poses.copy()
  if n == 1 {
    return cur
  }
  let dim = 3 * n
  for _it in 0..<iterations {
    let coo = @sparse.Coo::new(dim, dim)
    let rhs = Array::make(dim, 0.0)
    for k in 0..<dim {
      coo.push(k, k, if k < 3 { 1.0e6 } else { damping })
    }
    for f in factors {
      let ti = cur[f.from]
      let tj = cur[f.to]
      let err_se2 = f.measurement.inverse().compose(ti.inverse().compose(tj))
      let (ex, ey, ew) = err_se2.log()
      let e = [ex, ey, ew]
      let r_norm = (f.weight * (ex * ex + ey * ey + ew * ew)).sqrt()
      let w = f.weight * kernel.weight(r_norm)
      let ad = tj.inverse().compose(ti).adjoint()
      let ji = FixedArray::makei(9, fn(k) { -ad[k] })
      let base_i = 3 * f.from
      let base_j = 3 * f.to
      for c in 0..<3 {
        let mut g_ic = 0.0
        for r in 0..<3 {
          let j_rc = ji[r * 3 + c]
          g_ic = g_ic + j_rc * e[r]
          coo.push(base_i + c, base_j + r, w * j_rc)
          coo.push(base_j + r, base_i + c, w * j_rc)
        }
        rhs[base_i + c] = rhs[base_i + c] - w * g_ic
        for c2 in 0..<3 {
          let mut hij = 0.0
          for r in 0..<3 {
            hij = hij + ji[r * 3 + c] * ji[r * 3 + c2]
          }
          coo.push(base_i + c, base_i + c2, w * hij)
        }
      }
      for r in 0..<3 {
        coo.push(base_j + r, base_j + r, w)
        rhs[base_j + r] = rhs[base_j + r] - w * e[r]
      }
    }
    let h_csr = coo.to_csr()
    let sym = @sparse.SymbolicAnalysis::analyze(h_csr, ordering=Amd) catch {
      _ => raise @spec.Refused::Singular(at=0)
    }
    let num = @sparse.NumericFactor::factor(sym, h_csr, kind=Spd) catch {
      _ => raise @spec.Refused::NotPositiveDefinite(at=0)
    }
    let dx = num.solve(rhs[:]) catch {
      _ => raise @spec.Refused::Singular(at=0)
    }
    let mut step_norm = 0.0
    for i in 1..<n {
      let b = 3 * i
      let ux = dx[b]
      let uy = dx[b + 1]
      let uw = dx[b + 2]
      step_norm = step_norm + ux * ux + uy * uy + uw * uw
      cur[i] = cur[i].compose(@lie.Se2::exp(ux, uy, uw))
    }
    if step_norm.sqrt() < 1.0e-8 {
      break
    }
  }
  cur
}

///|
/// Relative pose constraint between pose node `i` and node `j` on `SE(3)`.
pub(all) struct Se3Factor {
  from : Int32
  to : Int32
  measurement : @lie.Se3
  weight : Double
}

///|
/// Solves an `SE(3)` pose graph with node `0` anchored using `@moonvec/sparse`
/// AMD ordering and SPD Cholesky factorization on the `se(3)` tangent space.
pub fn solve_se3_graph(
  poses : Array[@lie.Se3],
  factors : Array[Se3Factor],
  iterations~ : Int32 = 25,
  damping~ : Double = 1.0e-6,
) -> Array[@lie.Se3] raise @spec.Refused {
  solve_se3_graph_robust(
    poses,
    factors,
    kernel=RobustKernel::None,
    iterations~,
    damping~,
  )
}

///|
/// Solves an `SE(3)` pose graph with node `0` anchored using `@moonvec/sparse`
/// AMD/SPD Cholesky and an IRLS `RobustKernel` (e.g. `Huber`/`Cauchy`/`Dcs`).
pub fn solve_se3_graph_robust(
  poses : Array[@lie.Se3],
  factors : Array[Se3Factor],
  kernel~ : RobustKernel = RobustKernel::None,
  iterations~ : Int32 = 25,
  damping~ : Double = 1.0e-6,
) -> Array[@lie.Se3] raise @spec.Refused {
  let n = poses.length()
  if n == 0 {
    raise @spec.Refused::Empty
  }
  let cur = poses.copy()
  if n == 1 {
    return cur
  }
  let dim = 6 * n
  for _it in 0..<iterations {
    let coo = @sparse.Coo::new(dim, dim)
    let rhs = Array::make(dim, 0.0)
    for k in 0..<dim {
      coo.push(k, k, if k < 6 { 1.0e6 } else { damping })
    }
    for f in factors {
      let ti = cur[f.from]
      let tj = cur[f.to]
      let err_se3 = f.measurement.inverse().compose(ti.inverse().compose(tj))
      let (vx, vy, vz, wx, wy, wz) = err_se3.log()
      let e = [vx, vy, vz, wx, wy, wz]
      let r_norm = (f.weight *
      (vx * vx + vy * vy + vz * vz + wx * wx + wy * wy + wz * wz)).sqrt()
      let w = f.weight * kernel.weight(r_norm)
      let ad = tj.inverse().compose(ti).adjoint()
      let ji = FixedArray::makei(36, fn(k) { -ad[k] })
      let base_i = 6 * f.from
      let base_j = 6 * f.to
      for c in 0..<6 {
        let mut g_ic = 0.0
        for r in 0..<6 {
          let j_rc = ji[r * 6 + c]
          g_ic = g_ic + j_rc * e[r]
          coo.push(base_i + c, base_j + r, w * j_rc)
          coo.push(base_j + r, base_i + c, w * j_rc)
        }
        rhs[base_i + c] = rhs[base_i + c] - w * g_ic
        for c2 in 0..<6 {
          let mut hij = 0.0
          for r in 0..<6 {
            hij = hij + ji[r * 6 + c] * ji[r * 6 + c2]
          }
          coo.push(base_i + c, base_i + c2, w * hij)
        }
      }
      for r in 0..<6 {
        coo.push(base_j + r, base_j + r, w)
        rhs[base_j + r] = rhs[base_j + r] - w * e[r]
      }
    }
    let h_csr = coo.to_csr()
    let sym = @sparse.SymbolicAnalysis::analyze(h_csr, ordering=Amd) catch {
      _ => raise @spec.Refused::Singular(at=0)
    }
    let num = @sparse.NumericFactor::factor(sym, h_csr, kind=Spd) catch {
      _ => raise @spec.Refused::NotPositiveDefinite(at=0)
    }
    let dx = num.solve(rhs[:]) catch {
      _ => raise @spec.Refused::Singular(at=0)
    }
    let mut step_norm = 0.0
    for i in 1..<n {
      let b = 6 * i
      let vx = dx[b]
      let vy = dx[b + 1]
      let vz = dx[b + 2]
      let wx = dx[b + 3]
      let wy = dx[b + 4]
      let wz = dx[b + 5]
      step_norm = step_norm +
        vx * vx +
        vy * vy +
        vz * vz +
        wx * wx +
        wy * wy +
        wz * wz
      cur[i] = cur[i].compose(@lie.Se3::exp(vx, vy, vz, wx, wy, wz))
    }
    if step_norm.sqrt() < 1.0e-8 {
      break
    }
  }
  cur
}
