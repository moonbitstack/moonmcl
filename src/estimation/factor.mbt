// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Covariance square root helper plus SE(2) and SE(3) Lie-group pose-graph
// factor optimization via tangent-space Gauss-Newton (`@moonmath/lie`).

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
/// Solves an `SE(2)` pose graph with node `0` anchored by damped Gauss-Newton
/// optimization on the `se(2)` tangent space.
pub fn solve_se2_graph(
  poses : Array[@lie.Se2],
  factors : Array[Se2Factor],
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
    let h = @spec.mscale(@spec.meye(dim), damping)
    let g = @spec.vzeros(dim)
    // Strong anchor prior on node 0
    for k in 0..<3 {
      @spec.madd_to(h, k, k, 1.0e6)
    }
    for f in factors {
      let ti = cur[f.from]
      let tj = cur[f.to]
      // e = log(z^-1 * ti^-1 * tj)
      let err_se2 = f.measurement.inverse().compose(ti.inverse().compose(tj))
      let (ex, ey, ew) = err_se2.log()
      let e = [ex, ey, ew]
      // Exact left-invariant tangent Jacobians:
      // e = log(z^-1 * ti^-1 * tj), J_i = -Ad(tj^-1 * ti), J_j = +I
      let ad = tj.inverse().compose(ti).adjoint()
      let ji = FixedArray::makei(9, fn(k) { -ad[k] })
      let w = f.weight
      let base_i = 3 * f.from
      let base_j = 3 * f.to
      for c in 0..<3 {
        let mut g_ic = 0.0
        for r in 0..<3 {
          let j_rc = ji[r * 3 + c]
          g_ic = g_ic + j_rc * e[r]
          @spec.madd_to(h, base_i + c, base_j + r, w * j_rc)
          @spec.madd_to(h, base_j + r, base_i + c, w * j_rc)
        }
        @spec.vset(g, base_i + c, @spec.vget(g, base_i + c) + w * g_ic)
        for c2 in 0..<3 {
          let mut hij = 0.0
          for r in 0..<3 {
            hij = hij + ji[r * 3 + c] * ji[r * 3 + c2]
          }
          @spec.madd_to(h, base_i + c, base_i + c2, w * hij)
        }
      }
      for r in 0..<3 {
        @spec.madd_to(h, base_j + r, base_j + r, w)
        @spec.vset(g, base_j + r, @spec.vget(g, base_j + r) + w * e[r])
      }
    }
    let dx = @spec.msolve_vec(h, @spec.vnegate(g))
    let mut step_norm = 0.0
    for i in 1..<n {
      let b = 3 * i
      let ux = @spec.vget(dx, b)
      let uy = @spec.vget(dx, b + 1)
      let uw = @spec.vget(dx, b + 2)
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
/// Solves an `SE(3)` pose graph with node `0` anchored by damped Gauss-Newton
/// optimization on the `se(3)` tangent space.
pub fn solve_se3_graph(
  poses : Array[@lie.Se3],
  factors : Array[Se3Factor],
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
    let h = @spec.mscale(@spec.meye(dim), damping)
    let g = @spec.vzeros(dim)
    for k in 0..<6 {
      @spec.madd_to(h, k, k, 1.0e6)
    }
    for f in factors {
      let ti = cur[f.from]
      let tj = cur[f.to]
      let err_se3 = f.measurement.inverse().compose(ti.inverse().compose(tj))
      let (vx, vy, vz, wx, wy, wz) = err_se3.log()
      let e = [vx, vy, vz, wx, wy, wz]
      // Exact left-invariant tangent Jacobians:
      // e = log(z^-1 * ti^-1 * tj), J_i = -Ad(tj^-1 * ti), J_j = +I
      let ad = tj.inverse().compose(ti).adjoint()
      let ji = FixedArray::makei(36, fn(k) { -ad[k] })
      let w = f.weight
      let base_i = 6 * f.from
      let base_j = 6 * f.to
      for c in 0..<6 {
        let mut g_ic = 0.0
        for r in 0..<6 {
          let j_rc = ji[r * 6 + c]
          g_ic = g_ic + j_rc * e[r]
          @spec.madd_to(h, base_i + c, base_j + r, w * j_rc)
          @spec.madd_to(h, base_j + r, base_i + c, w * j_rc)
        }
        @spec.vset(g, base_i + c, @spec.vget(g, base_i + c) + w * g_ic)
        for c2 in 0..<6 {
          let mut hij = 0.0
          for r in 0..<6 {
            hij = hij + ji[r * 6 + c] * ji[r * 6 + c2]
          }
          @spec.madd_to(h, base_i + c, base_i + c2, w * hij)
        }
      }
      for r in 0..<6 {
        @spec.madd_to(h, base_j + r, base_j + r, w)
        @spec.vset(g, base_j + r, @spec.vget(g, base_j + r) + w * e[r])
      }
    }
    let dx = @spec.msolve_vec(h, @spec.vnegate(g))
    let mut step_norm = 0.0
    for i in 1..<n {
      let b = 6 * i
      let vx = @spec.vget(dx, b)
      let vy = @spec.vget(dx, b + 1)
      let vz = @spec.vget(dx, b + 2)
      let wx = @spec.vget(dx, b + 3)
      let wy = @spec.vget(dx, b + 4)
      let wz = @spec.vget(dx, b + 5)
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
