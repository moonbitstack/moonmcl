// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Recursive Newton-Euler inverse dynamics (`rnea`), total mechanical energy,
// analytical link body Jacobian, and centroidal momentum matrix (`CMM`).

///|
/// Recursive Newton-Euler Algorithm (`O(N)` inverse dynamics): computes joint
/// torques `tau` realizing generalized coordinates `q`, velocities `qd`, and
/// accelerations `qdd`.
pub fn FeatherstoneModel::rnea(
  self : FeatherstoneModel,
  q : Array[Double],
  qd : Array[Double],
  qdd : Array[Double],
) -> Array[Double] {
  let n = self.links.length()
  let v = Array::make(n, SpatialVec::zero())
  let a = Array::make(n, SpatialVec::zero())
  let f = Array::make(n, SpatialVec::zero())
  let xup : Array[SpatialMat] = []
  let a_grav = SpatialVec::new(
    0.0,
    0.0,
    0.0,
    -self.gravity.0,
    -self.gravity.1,
    -self.gravity.2,
  )
  for i in 0..<n {
    let link = self.links[i]
    let xi = link_transform(link, q[i])
    xup.push(xi)
    let vj = link.axis.scale(qd[i])
    if link.parent < 0 {
      v[i] = vj
      a[i] = xi.apply(a_grav).add(link.axis.scale(qdd[i]))
    } else {
      let p = link.parent
      v[i] = xi.apply(v[p]).add(vj)
      a[i] = xi.apply(a[p]).add(link.axis.scale(qdd[i])).add(cross_m(v[i], vj))
    }
    let iv = link.inertia.apply(v[i])
    f[i] = link.inertia.apply(a[i]).add(cross_f(v[i], iv))
  }
  let tau = Array::make(n, 0.0)
  let mut i = n - 1
  while i >= 0 {
    let link = self.links[i]
    tau[i] = link.axis.dot(f[i])
    if link.parent >= 0 {
      let p = link.parent
      f[p] = f[p].add(plucker_force_to_parent(xup[i]).apply(f[i]))
    }
    i = i - 1
  }
  tau
}

///|
/// Total mechanical energy (kinetic + gravitational potential) of the chain.
pub fn FeatherstoneModel::energy(
  self : FeatherstoneModel,
  q : Array[Double],
  qd : Array[Double],
) -> Double {
  let n = self.links.length()
  let v = Array::make(n, SpatialVec::zero())
  let mut ke = 0.0
  let mut pe = 0.0
  let xup = Array::makei(n, fn(i) { link_transform(self.links[i], q[i]) })
  let rs : Array[@lie.So3] = []
  let ps : Array[(Double, Double, Double)] = []
  for i in 0..<n {
    let link = self.links[i]
    let vj = link.axis.scale(qd[i])
    let px = link.pos.0 + link.axis.data[3] * q[i]
    let py = link.pos.1 + link.axis.data[4] * q[i]
    let pz = link.pos.2 + link.axis.data[5] * q[i]
    let (r_world, p_world) = if link.parent < 0 {
      v[i] = vj
      (
        @lie.So3::exp(
          link.axis.data[0] * q[i],
          link.axis.data[1] * q[i],
          link.axis.data[2] * q[i],
        ),
        (px, py, pz),
      )
    } else {
      let p = link.parent
      v[i] = xup[i].apply(v[p]).add(vj)
      let dp = rs[p].act(px, py, pz)
      (
        rs[p].compose(
          @lie.So3::exp(
            link.axis.data[0] * q[i],
            link.axis.data[1] * q[i],
            link.axis.data[2] * q[i],
          ),
        ),
        (ps[p].0 + dp.0, ps[p].1 + dp.1, ps[p].2 + dp.2),
      )
    }
    rs.push(r_world)
    ps.push(p_world)
    ke = ke + 0.5 * v[i].dot(link.inertia.apply(v[i]))
    let mass = link.inertia.m[35]
    if mass > 0.0 {
      let cx = -link.inertia.m[11] / mass
      let cy = link.inertia.m[5] / mass
      let cz = -link.inertia.m[4] / mass
      let cw = r_world.act(cx, cy, cz)
      let wx = p_world.0 + cw.0
      let wy = p_world.1 + cw.1
      let wz = p_world.2 + cw.2
      pe = pe -
        mass * (self.gravity.0 * wx + self.gravity.1 * wy + self.gravity.2 * wz)
    }
  }
  ke + pe
}

///|
/// Computes the 6xN body-frame spatial Jacobian for `target_link` at `q`.
pub fn FeatherstoneModel::body_jacobian(
  self : FeatherstoneModel,
  q : Array[Double],
  target_link : Int32,
) -> @vec.NDArray {
  let n = self.links.length()
  let jac = @spec.mzeros(6, n)
  if target_link < 0 || target_link >= n {
    return jac
  }
  let xup = Array::makei(n, fn(i) { link_transform(self.links[i], q[i]) })
  let mut x_to_target = SpatialMat::identity()
  let mut j = target_link
  while j >= 0 {
    let col = x_to_target.apply(self.links[j].axis)
    for r in 0..<6 {
      @spec.mset(jac, r, j, col.data[r])
    }
    x_to_target = x_to_target.mul(xup[j])
    j = self.links[j].parent
  }
  jac
}

///|
/// Computes the total mass, world-frame centre of mass `(x, y, z)`, and the
/// world-frame spatial momentum `(hx, hy, hz, px, py, pz)` about the origin.
pub fn FeatherstoneModel::centroidal_momentum(
  self : FeatherstoneModel,
  q : Array[Double],
  qd : Array[Double],
) -> (Double, (Double, Double, Double), SpatialVec) {
  let n = self.links.length()
  let v = Array::make(n, SpatialVec::zero())
  let xup = Array::makei(n, fn(i) { link_transform(self.links[i], q[i]) })
  let rs : Array[@lie.So3] = []
  let ps : Array[(Double, Double, Double)] = []
  let mut total_mass = 0.0
  let mut com_x = 0.0
  let mut com_y = 0.0
  let mut com_z = 0.0
  let mut h_world = SpatialVec::zero()
  for i in 0..<n {
    let link = self.links[i]
    let vj = link.axis.scale(qd[i])
    let px = link.pos.0 + link.axis.data[3] * q[i]
    let py = link.pos.1 + link.axis.data[4] * q[i]
    let pz = link.pos.2 + link.axis.data[5] * q[i]
    let (r_world, p_world) = if link.parent < 0 {
      v[i] = vj
      (
        @lie.So3::exp(
          link.axis.data[0] * q[i],
          link.axis.data[1] * q[i],
          link.axis.data[2] * q[i],
        ),
        (px, py, pz),
      )
    } else {
      let p = link.parent
      v[i] = xup[i].apply(v[p]).add(vj)
      let dp = rs[p].act(px, py, pz)
      (
        rs[p].compose(
          @lie.So3::exp(
            link.axis.data[0] * q[i],
            link.axis.data[1] * q[i],
            link.axis.data[2] * q[i],
          ),
        ),
        (ps[p].0 + dp.0, ps[p].1 + dp.1, ps[p].2 + dp.2),
      )
    }
    rs.push(r_world)
    ps.push(p_world)
    let mass = link.inertia.m[35]
    if mass > 0.0 {
      let cx = -link.inertia.m[11] / mass
      let cy = link.inertia.m[5] / mass
      let cz = -link.inertia.m[4] / mass
      let cw = r_world.act(cx, cy, cz)
      total_mass = total_mass + mass
      com_x = com_x + mass * (p_world.0 + cw.0)
      com_y = com_y + mass * (p_world.1 + cw.1)
      com_z = com_z + mass * (p_world.2 + cw.2)
    }
    let h_local = link.inertia.apply(v[i])
    let n_w = r_world.act(h_local.data[0], h_local.data[1], h_local.data[2])
    let f_w = r_world.act(h_local.data[3], h_local.data[4], h_local.data[5])
    let rx = p_world.0
    let ry = p_world.1
    let rz = p_world.2
    let h_i = SpatialVec::new(
      n_w.0 + ry * f_w.2 - rz * f_w.1,
      n_w.1 + rz * f_w.0 - rx * f_w.2,
      n_w.2 + rx * f_w.1 - ry * f_w.0,
      f_w.0,
      f_w.1,
      f_w.2,
    )
    h_world = h_world.add(h_i)
  }
  let com = if total_mass > 1.0e-15 {
    (com_x / total_mass, com_y / total_mass, com_z / total_mass)
  } else {
    (0.0, 0.0, 0.0)
  }
  (total_mass, com, h_world)
}

///|
/// Computes the 6xN world-frame spatial Jacobian (angular top 3, linear bottom 3)
/// for `target_link` at joint configuration `q`.
pub fn FeatherstoneModel::world_jacobian(
  self : FeatherstoneModel,
  q : Array[Double],
  target_link : Int32,
) -> @vec.NDArray {
  let n = self.links.length()
  let jac = @spec.mzeros(6, n)
  if target_link < 0 || target_link >= n {
    return jac
  }
  let rs : Array[@lie.So3] = []
  let ps : Array[(Double, Double, Double)] = []
  for i in 0..<n {
    let link = self.links[i]
    let px = link.pos.0 + link.axis.data[3] * q[i]
    let py = link.pos.1 + link.axis.data[4] * q[i]
    let pz = link.pos.2 + link.axis.data[5] * q[i]
    let r_loc = @lie.So3::exp(
      link.axis.data[0] * q[i],
      link.axis.data[1] * q[i],
      link.axis.data[2] * q[i],
    )
    if link.parent < 0 {
      rs.push(r_loc)
      ps.push((px, py, pz))
    } else {
      let p = link.parent
      let dp = rs[p].act(px, py, pz)
      rs.push(rs[p].compose(r_loc))
      ps.push((ps[p].0 + dp.0, ps[p].1 + dp.1, ps[p].2 + dp.2))
    }
  }
  let p_target = ps[target_link]
  let mut j = target_link
  while j >= 0 {
    let link = self.links[j]
    let r_w = rs[j]
    let p_j = ps[j]
    let w_w = r_w.act(link.axis.data[0], link.axis.data[1], link.axis.data[2])
    let v_w = r_w.act(link.axis.data[3], link.axis.data[4], link.axis.data[5])
    // Linear velocity of target origin due to joint j: v_w + w_w x (p_target - p_j)
    let rx = p_target.0 - p_j.0
    let ry = p_target.1 - p_j.1
    let rz = p_target.2 - p_j.2
    let lin_x = v_w.0 + (w_w.1 * rz - w_w.2 * ry)
    let lin_y = v_w.1 + (w_w.2 * rx - w_w.0 * rz)
    let lin_z = v_w.2 + (w_w.0 * ry - w_w.1 * rx)
    @spec.mset(jac, 0, j, w_w.0)
    @spec.mset(jac, 1, j, w_w.1)
    @spec.mset(jac, 2, j, w_w.2)
    @spec.mset(jac, 3, j, lin_x)
    @spec.mset(jac, 4, j, lin_y)
    @spec.mset(jac, 5, j, lin_z)
    j = link.parent
  }
  jac
}

///|
/// Computes the body-frame spatial acceleration bias term `J_dot(q, qd) * qd`
/// for `target_link` (i.e. spatial acceleration when `qdd = 0` and gravity is zero).
pub fn FeatherstoneModel::jacobian_bias(
  self : FeatherstoneModel,
  q : Array[Double],
  qd : Array[Double],
  target_link : Int32,
) -> SpatialVec {
  let n = self.links.length()
  if target_link < 0 || target_link >= n {
    return SpatialVec::zero()
  }
  let v = Array::make(n, SpatialVec::zero())
  let a = Array::make(n, SpatialVec::zero())
  for i in 0..<n {
    let link = self.links[i]
    let xi = link_transform(link, q[i])
    let vj = link.axis.scale(qd[i])
    if link.parent < 0 {
      v[i] = vj
      a[i] = SpatialVec::zero()
    } else {
      let p = link.parent
      v[i] = xi.apply(v[p]).add(vj)
      a[i] = xi.apply(a[p]).add(cross_m(v[i], vj))
    }
  }
  a[target_link]
}

///|
/// Computes the 6xN centroidal momentum matrix `A_G(q)` mapping generalized
/// velocities `qd` to spatial momentum `(hx, hy, hz, px, py, pz)` expressed
/// in the world frame about the whole-body centre of mass.
pub fn FeatherstoneModel::centroidal_momentum_matrix(
  self : FeatherstoneModel,
  q : Array[Double],
) -> @vec.NDArray {
  let n = self.links.length()
  let cmm = @spec.mzeros(6, n)
  let (_, com, _) = self.centroidal_momentum(q, Array::make(n, 0.0))
  let unit = Array::make(n, 0.0)
  for j in 0..<n {
    unit[j] = 1.0
    let (_, _, h_origin) = self.centroidal_momentum(q, unit)
    unit[j] = 0.0
    // Shift angular momentum from origin to COM: h_G = h_O - com x p
    let px = h_origin.data[3]
    let py = h_origin.data[4]
    let pz = h_origin.data[5]
    let gx = h_origin.data[0] - (com.1 * pz - com.2 * py)
    let gy = h_origin.data[1] - (com.2 * px - com.0 * pz)
    let gz = h_origin.data[2] - (com.0 * py - com.1 * px)
    @spec.mset(cmm, 0, j, gx)
    @spec.mset(cmm, 1, j, gy)
    @spec.mset(cmm, 2, j, gz)
    @spec.mset(cmm, 3, j, px)
    @spec.mset(cmm, 4, j, py)
    @spec.mset(cmm, 5, j, pz)
  }
  cmm
}
