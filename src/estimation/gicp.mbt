// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Generalized ICP (`gicp`, Segal et al. RSS 2009): distribution-to-distribution
// SE(3) point-cloud registration using plane-regularized surface covariances
// accelerated by `@moonmath/spatial.Bvh3`.

///|
/// Constructs a rank-regularized 3x3 plane covariance matrix
/// `C = I - (1 - eps) * n n^T` aligned with unit normal `n`.
fn plane_covariance(n : (Double, Double, Double), eps : Double) -> @vec.NDArray {
  let len = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt()
  let (nx, ny, nz) = if len > 1.0e-12 {
    (n.0 / len, n.1 / len, n.2 / len)
  } else {
    (0.0, 0.0, 1.0)
  }
  let s = 1.0 - eps
  let c = @spec.meye(3)
  @spec.madd_to(c, 0, 0, -s * nx * nx)
  @spec.madd_to(c, 0, 1, -s * nx * ny)
  @spec.madd_to(c, 0, 2, -s * nx * nz)
  @spec.madd_to(c, 1, 0, -s * ny * nx)
  @spec.madd_to(c, 1, 1, -s * ny * ny)
  @spec.madd_to(c, 1, 2, -s * ny * nz)
  @spec.madd_to(c, 2, 0, -s * nz * nx)
  @spec.madd_to(c, 2, 1, -s * nz * ny)
  @spec.madd_to(c, 2, 2, -s * nz * nz)
  c
}

///|
/// Generalized Iterative Closest Point (`GICP`) registration on `SE(3)`.
///
/// Models each point as a local Gaussian surface patch with covariance
/// `C_i = I - (1 - eps) * n_i n_i^T` and minimizes the sum of Mahalanobis
/// residuals `r^T (C_t + R C_s R^T)^-1 r` via left-perturbation Gauss-Newton.
pub fn gicp(
  source : Array[(Double, Double, Double)],
  source_normals : Array[(Double, Double, Double)],
  target : Array[(Double, Double, Double)],
  target_normals : Array[(Double, Double, Double)],
  initial~ : @lie.Se3 = @lie.Se3::identity(),
  plane_eps~ : Double = 1.0e-3,
  max_iter~ : Int32 = 25,
  tolerance~ : Double = 1.0e-6,
) -> @lie.Se3 raise @spec.Refused {
  if source.length() == 0 || source_normals.length() != source.length() {
    raise @spec.Refused::Dimension(
      got=source_normals.length(),
      want=source.length(),
    )
  }
  if target.length() == 0 || target_normals.length() != target.length() {
    raise @spec.Refused::Dimension(
      got=target_normals.length(),
      want=target.length(),
    )
  }
  let entries = Array::makei(target.length(), fn(i) {
    let p = target[i]
    let v = @moonmath.Vec3::new(
      Float::from_double(p.0),
      Float::from_double(p.1),
      Float::from_double(p.2),
    )
    (@moonmath.Aabb3::new(v, v), i)
  })
  let bvh = @spatial.Bvh3::build(entries)
  let c_src = source_normals.map(fn(n) { plane_covariance(n, plane_eps) })
  let c_tgt = target_normals.map(fn(n) { plane_covariance(n, plane_eps) })
  let mut pose = initial
  for _ in 0..<max_iter {
    let rm = pose.rot.matrix()
    let rot = @spec.mof([
      [rm[0], rm[1], rm[2]],
      [rm[3], rm[4], rm[5]],
      [rm[6], rm[7], rm[8]],
    ])
    let rot_t = @spec.mtrans(rot)
    let h = @spec.mscale(@spec.meye(6), 1.0e-6)
    let g = @spec.vzeros(6)
    let mut matched = 0
    for i in 0..<source.length() {
      let s = source[i]
      let sp = pose.act(s.0, s.1, s.2)
      let qv = @moonmath.Vec3::new(
        Float::from_double(sp.0),
        Float::from_double(sp.1),
        Float::from_double(sp.2),
      )
      match bvh.nearest(qv) {
        None => continue
        Some((_d, idx)) => {
          let t = target[idx]
          let r_vec = @spec.vof([sp.0 - t.0, sp.1 - t.1, sp.2 - t.2])
          let c_comb = @spec.madd(
            c_tgt[idx],
            @spec.mmul(@spec.mmul(rot, c_src[i]), rot_t),
          )
          let info = @spec.minv(c_comb) catch { _ => @spec.meye(3) }
          // Jacobian of (exp(xi) * T * s) wrt left tangent xi = [v, w] is [I, -[sp]x]
          let j = @spec.mof([
            [1.0, 0.0, 0.0, 0.0, sp.2, -sp.1],
            [0.0, 1.0, 0.0, -sp.2, 0.0, sp.0],
            [0.0, 0.0, 1.0, sp.1, -sp.0, 0.0],
          ])
          let jt_info = @spec.mmul(@spec.mtrans(j), info)
          let hj = @spec.mmul(jt_info, j)
          let gj = @spec.mapply(jt_info, r_vec)
          for a in 0..<6 {
            @spec.vset(g, a, @spec.vget(g, a) - @spec.vget(gj, a))
            for b in 0..<6 {
              @spec.madd_to(h, a, b, @spec.mget(hj, a, b))
            }
          }
          matched = matched + 1
        }
      }
    }
    if matched < 3 {
      break
    }
    let dx = @spec.msolve_vec(h, g)
    let norm = @spec.vnorm(dx)
    pose = @lie.Se3::exp(
      @spec.vget(dx, 0),
      @spec.vget(dx, 1),
      @spec.vget(dx, 2),
      @spec.vget(dx, 3),
      @spec.vget(dx, 4),
      @spec.vget(dx, 5),
    ).compose(pose)
    if norm < tolerance {
      break
    }
  }
  pose
}
