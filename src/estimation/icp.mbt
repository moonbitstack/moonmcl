// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 3D point-cloud registration: `Bvh3`-accelerated Point-to-Plane ICP and
// `TEASER++` (Translation-Invariant Measurements + `@moongraph/clique` max-clique
// outlier rejection + GNC-TLS rotation + component-wise translation voting).

///|
/// Result of `teaser_register` with rotation/inlier certificate.
#derive(Debug)
pub(all) struct TeaserResult {
  /// Estimated rigid transformation mapping `source` into `target`.
  pose : @lie.Se3
  /// Indices of surviving inlier correspondences after max-clique & GNC-TLS.
  inliers : Array[Int32]
  /// Fraction of correspondences accepted as inliers `[0, 1]`.
  inlier_ratio : Double
  /// Maximum translation residual across surviving inliers.
  max_residual : Double
}

///|
/// Computes the Euclidean norm of a 3D point difference.
fn dist3(a : (Double, Double, Double), b : (Double, Double, Double)) -> Double {
  let dx = a.0 - b.0
  let dy = a.1 - b.1
  let dz = a.2 - b.2
  (dx * dx + dy * dy + dz * dz).sqrt()
}

///|
/// Builds an orthogonal Procrustes / Kabsch rotation `R` in `SO(3)` mapping
/// weighted source vectors `src[i]` to target vectors `dst[i]`.
fn kabsch_so3(
  src : Array[(Double, Double, Double)],
  dst : Array[(Double, Double, Double)],
  weights : Array[Double],
) -> @lie.So3 {
  let mut w_sum = 0.0
  let mut cx = 0.0
  let mut cy = 0.0
  let mut cz = 0.0
  let mut dx_c = 0.0
  let mut dy_c = 0.0
  let mut dz_c = 0.0
  for i in 0..<src.length() {
    let w = weights[i]
    if w <= 0.0 {
      continue
    }
    w_sum = w_sum + w
    cx = cx + w * src[i].0
    cy = cy + w * src[i].1
    cz = cz + w * src[i].2
    dx_c = dx_c + w * dst[i].0
    dy_c = dy_c + w * dst[i].1
    dz_c = dz_c + w * dst[i].2
  }
  if w_sum <= 1.0e-15 {
    return @lie.So3::identity()
  }
  cx = cx / w_sum
  cy = cy / w_sum
  cz = cz / w_sum
  dx_c = dx_c / w_sum
  dy_c = dy_c / w_sum
  dz_c = dz_c / w_sum
  // 3x3 cross-covariance H = sum w_i (dst_i - dc) (src_i - sc)^T
  let h = @spec.mzeros(3, 3)
  for i in 0..<src.length() {
    let w = weights[i]
    if w <= 0.0 {
      continue
    }
    let sx = src[i].0 - cx
    let sy = src[i].1 - cy
    let sz = src[i].2 - cz
    let tx = dst[i].0 - dx_c
    let ty = dst[i].1 - dy_c
    let tz = dst[i].2 - dz_c
    @spec.madd_to(h, 0, 0, w * tx * sx)
    @spec.madd_to(h, 0, 1, w * tx * sy)
    @spec.madd_to(h, 0, 2, w * tx * sz)
    @spec.madd_to(h, 1, 0, w * ty * sx)
    @spec.madd_to(h, 1, 1, w * ty * sy)
    @spec.madd_to(h, 1, 2, w * ty * sz)
    @spec.madd_to(h, 2, 0, w * tz * sx)
    @spec.madd_to(h, 2, 1, w * tz * sy)
    @spec.madd_to(h, 2, 2, w * tz * sz)
  }
  let (u, _s, vt) = @spec.msvd(h) catch { _ => return @lie.So3::identity() }
  let mut r = @spec.mmul(u, vt)
  let det = @spec.mdet(r) catch { _ => 1.0 }
  if det < 0.0 {
    let u_fix = @spec.vclone(u)
    for k in 0..<3 {
      @spec.mset(u_fix, k, 2, -@spec.mget(u_fix, k, 2))
    }
    r = @spec.mmul(u_fix, vt)
  }
  // Extract quaternion (w, x, y, z) from proper orthogonal matrix and convert to So3 via exp
  let r00 = @spec.mget(r, 0, 0)
  let r11 = @spec.mget(r, 1, 1)
  let r22 = @spec.mget(r, 2, 2)
  let trace = r00 + r11 + r22
  let (qw, qx, qy, qz) = if trace > 0.0 {
    let s = (trace + 1.0).sqrt() * 2.0
    (
      0.25 * s,
      (@spec.mget(r, 2, 1) - @spec.mget(r, 1, 2)) / s,
      (@spec.mget(r, 0, 2) - @spec.mget(r, 2, 0)) / s,
      (@spec.mget(r, 1, 0) - @spec.mget(r, 0, 1)) / s,
    )
  } else if r00 > r11 && r00 > r22 {
    let s = (1.0 + r00 - r11 - r22).sqrt() * 2.0
    (
      (@spec.mget(r, 2, 1) - @spec.mget(r, 1, 2)) / s,
      0.25 * s,
      (@spec.mget(r, 0, 1) + @spec.mget(r, 1, 0)) / s,
      (@spec.mget(r, 0, 2) + @spec.mget(r, 2, 0)) / s,
    )
  } else if r11 > r22 {
    let s = (1.0 + r11 - r00 - r22).sqrt() * 2.0
    (
      (@spec.mget(r, 0, 2) - @spec.mget(r, 2, 0)) / s,
      (@spec.mget(r, 0, 1) + @spec.mget(r, 1, 0)) / s,
      0.25 * s,
      (@spec.mget(r, 1, 2) + @spec.mget(r, 2, 1)) / s,
    )
  } else {
    let s = (1.0 + r22 - r00 - r11).sqrt() * 2.0
    (
      (@spec.mget(r, 1, 0) - @spec.mget(r, 0, 1)) / s,
      (@spec.mget(r, 0, 2) + @spec.mget(r, 2, 0)) / s,
      (@spec.mget(r, 1, 2) + @spec.mget(r, 2, 1)) / s,
      0.25 * s,
    )
  }
  let q_norm = (qw * qw + qx * qx + qy * qy + qz * qz).sqrt()
  let mut w_n = qw / q_norm
  let mut x_n = qx / q_norm
  let mut y_n = qy / q_norm
  let mut z_n = qz / q_norm
  if w_n < 0.0 {
    w_n = -w_n
    x_n = -x_n
    y_n = -y_n
    z_n = -z_n
  }
  let v_norm = (x_n * x_n + y_n * y_n + z_n * z_n).sqrt()
  if v_norm < 1.0e-12 {
    @lie.So3::identity()
  } else {
    let theta = 2.0 * @math.atan2(v_norm, w_n)
    let scale = theta / v_norm
    @lie.So3::exp(x_n * scale, y_n * scale, z_n * scale)
  }
}

///|
/// Computes the median of a double slice (used for robust translation voting).
fn median_scalar(values : Array[Double]) -> Double {
  let copy = values.copy()
  copy.sort()
  let n = copy.length()
  if n == 0 {
    0.0
  } else if n % 2 == 1 {
    copy[n / 2]
  } else {
    0.5 * (copy[n / 2 - 1] + copy[n / 2])
  }
}

///|
/// Certifiable outlier-robust 3D registration (`TEASER++` style):
/// 1. Builds the TIM norm-consistency graph over correspondences.
/// 2. Extracts the maximum clique via `@moongraph/clique.maximal_cliques`.
/// 3. Runs GNC-TLS rotation estimation (`kabsch_so3`) on surviving pairs.
/// 4. Recovers translation via component-wise median voting.
pub fn teaser_register(
  source : Array[(Double, Double, Double)],
  target : Array[(Double, Double, Double)],
  noise_bound~ : Double = 0.05,
) -> TeaserResult raise @spec.Refused {
  let n = source.length()
  if n < 3 || target.length() != n {
    raise @spec.Refused::Dimension(got=target.length(), want=n)
  }
  let tim_tol = 2.0 * noise_bound
  // 1. Build consistency graph where edge (i, j) exists iff ||d_src(i,j) - d_dst(i,j)|| <= 2*beta
  let g : @moongraph.Graph[Int32, Unit] = @moongraph.Graph::new(directed=false)
  for i in 0..<n {
    ignore(g.add_node(i))
  }
  for i in 0..<n {
    for j in (i + 1)..<n {
      let ds = dist3(source[i], source[j])
      let dt = dist3(target[i], target[j])
      if (ds - dt).abs() <= tim_tol {
        ignore(g.add_edge(i, j, ()))
      }
    }
  }
  // 2. Maximum clique outlier pruning via @moongraph/clique
  let cliques = @clique.maximal_cliques(g)
  let mut best_clique : Array[Int32] = []
  for c in cliques.members {
    if c.length() > best_clique.length() {
      best_clique = c
    }
  }
  if best_clique.length() < 3 {
    best_clique = Array::makei(n, fn(i) { i })
  }
  let s_sub = best_clique.map(fn(i) { source[i] })
  let t_sub = best_clique.map(fn(i) { target[i] })
  // 3. GNC-TLS rotation refinement
  let c2 = noise_bound * noise_bound * 4.0
  let weights = Array::make(s_sub.length(), 1.0)
  let mut rot = kabsch_so3(s_sub, t_sub, weights)
  let mut mu = 1.0
  for _ in 0..<10 {
    let txs : Array[Double] = []
    let tys : Array[Double] = []
    let tzs : Array[Double] = []
    for i in 0..<s_sub.length() {
      let rs = rot.act(s_sub[i].0, s_sub[i].1, s_sub[i].2)
      txs.push(t_sub[i].0 - rs.0)
      tys.push(t_sub[i].1 - rs.1)
      tzs.push(t_sub[i].2 - rs.2)
    }
    let tx = median_scalar(txs)
    let ty = median_scalar(tys)
    let tz = median_scalar(tzs)
    let t1 = (mu + 1.0) / mu * c2
    let t2 = mu / (mu + 1.0) * c2
    for i in 0..<s_sub.length() {
      let rs = rot.act(s_sub[i].0, s_sub[i].1, s_sub[i].2)
      let ex = t_sub[i].0 - rs.0 - tx
      let ey = t_sub[i].1 - rs.1 - ty
      let ez = t_sub[i].2 - rs.2 - tz
      let r2 = ex * ex + ey * ey + ez * ez
      weights[i] = if r2 <= t2 {
        1.0
      } else if r2 >= t1 {
        0.0
      } else {
        (c2 * mu * (mu + 1.0) / r2).sqrt() - mu
      }
    }
    rot = kabsch_so3(s_sub, t_sub, weights)
    mu = mu * 1.4
  }
  // 4. Final median translation voting
  let txs : Array[Double] = []
  let tys : Array[Double] = []
  let tzs : Array[Double] = []
  for i in 0..<best_clique.length() {
    let idx = best_clique[i]
    let rs = rot.act(source[idx].0, source[idx].1, source[idx].2)
    txs.push(target[idx].0 - rs.0)
    tys.push(target[idx].1 - rs.1)
    tzs.push(target[idx].2 - rs.2)
  }
  let tx = median_scalar(txs)
  let ty = median_scalar(tys)
  let tz = median_scalar(tzs)
  let mut max_res = 0.0
  for idx in best_clique {
    let rs = rot.act(source[idx].0, source[idx].1, source[idx].2)
    let err = dist3((rs.0 + tx, rs.1 + ty, rs.2 + tz), target[idx])
    if err > max_res {
      max_res = err
    }
  }
  {
    pose: @lie.Se3::new(rot, tx, ty, tz),
    inliers: best_clique,
    inlier_ratio: best_clique.length().to_double() / n.to_double(),
    max_residual: max_res,
  }
}

///|
/// `Bvh3`-accelerated Point-to-Plane ICP fine registration on `SE(3)`.
pub fn icp_point_to_plane(
  source : Array[(Double, Double, Double)],
  target : Array[(Double, Double, Double)],
  normals : Array[(Double, Double, Double)],
  initial~ : @lie.Se3 = @lie.Se3::identity(),
  max_iter~ : Int32 = 25,
  tolerance~ : Double = 1.0e-6,
) -> @lie.Se3 raise @spec.Refused {
  if target.length() == 0 || normals.length() != target.length() {
    raise @spec.Refused::Dimension(got=normals.length(), want=target.length())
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
  let mut pose = initial
  for _ in 0..<max_iter {
    let h = @spec.mscale(@spec.meye(6), 1.0e-6)
    let g = @spec.vzeros(6)
    let mut matched = 0
    for s in source {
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
          let nrm = normals[idx]
          let r = (sp.0 - t.0) * nrm.0 +
            (sp.1 - t.1) * nrm.1 +
            (sp.2 - t.2) * nrm.2
          // Cross product sp x n
          let cx = sp.1 * nrm.2 - sp.2 * nrm.1
          let cy = sp.2 * nrm.0 - sp.0 * nrm.2
          let cz = sp.0 * nrm.1 - sp.1 * nrm.0
          let j = [nrm.0, nrm.1, nrm.2, cx, cy, cz]
          for a in 0..<6 {
            @spec.vset(g, a, @spec.vget(g, a) - j[a] * r)
            for b in 0..<6 {
              @spec.madd_to(h, a, b, j[a] * j[b])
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
