// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Composite Rigid-Body Algorithm (`crba`) and Articulated-Body Algorithm (`aba`).

///|
/// Composite Rigid-Body Algorithm (`CRBA`): computes the symmetric positive
/// definite joint-space inertia matrix `M(q)` as an `n x n` `@vec.NDArray`.
pub fn FeatherstoneModel::crba(
  self : FeatherstoneModel,
  q : Array[Double],
) -> @vec.NDArray {
  let n = self.links.length()
  let xup = Array::makei(n, fn(i) { link_transform(self.links[i], q[i]) })
  let ic = Array::makei(n, fn(i) { self.links[i].inertia })
  let h_mat = @spec.mzeros(n, n)
  let mut i = n - 1
  while i >= 0 {
    let p = self.links[i].parent
    if p >= 0 {
      let xt = plucker_force_to_parent(xup[i])
      ic[p] = ic[p].add(xt.mul(ic[i]).mul(xup[i]))
    }
    let mut fh = ic[i].apply(self.links[i].axis)
    @spec.mset(h_mat, i, i, self.links[i].axis.dot(fh))
    let mut j = i
    while self.links[j].parent >= 0 {
      fh = plucker_force_to_parent(xup[j]).apply(fh)
      j = self.links[j].parent
      let val = fh.dot(self.links[j].axis)
      @spec.mset(h_mat, i, j, val)
      @spec.mset(h_mat, j, i, val)
    }
    i = i - 1
  }
  h_mat
}

///|
/// Articulated-Body Algorithm (`ABA`, `O(N)` forward dynamics): computes joint
/// accelerations `qdd` resulting from applied joint torques `tau`.
pub fn FeatherstoneModel::aba(
  self : FeatherstoneModel,
  q : Array[Double],
  qd : Array[Double],
  tau : Array[Double],
) -> Array[Double] {
  let n = self.links.length()
  let v = Array::make(n, SpatialVec::zero())
  let c = Array::make(n, SpatialVec::zero())
  let ia = Array::makei(n, fn(i) { self.links[i].inertia })
  let pa = Array::make(n, SpatialVec::zero())
  let xup = Array::makei(n, fn(i) { link_transform(self.links[i], q[i]) })
  let u_vec = Array::make(n, SpatialVec::zero())
  let d_inv = Array::make(n, 0.0)
  let u_sc = Array::make(n, 0.0)
  for i in 0..<n {
    let link = self.links[i]
    let vj = link.axis.scale(qd[i])
    if link.parent < 0 {
      v[i] = vj
      c[i] = SpatialVec::zero()
    } else {
      let p = link.parent
      v[i] = xup[i].apply(v[p]).add(vj)
      c[i] = cross_m(v[i], vj)
    }
    let iv = link.inertia.apply(v[i])
    pa[i] = cross_f(v[i], iv)
  }
  let mut i = n - 1
  while i >= 0 {
    let link = self.links[i]
    let s = link.axis
    u_vec[i] = ia[i].apply(s)
    let d = s.dot(u_vec[i])
    d_inv[i] = if d.abs() > 1.0e-15 { 1.0 / d } else { 0.0 }
    u_sc[i] = tau[i] - s.dot(pa[i])
    if link.parent >= 0 {
      let p = link.parent
      let outer = FixedArray::makei(36, fn(k) {
        let r = k / 6
        let col = k % 6
        u_vec[i].data[r] * u_vec[i].data[col] * d_inv[i]
      })
      let ia_eff = ia[i].sub({ m: outer, })
      let pa_eff = pa[i]
        .add(ia_eff.apply(c[i]))
        .add(u_vec[i].scale(u_sc[i] * d_inv[i]))
      let xt = plucker_force_to_parent(xup[i])
      ia[p] = ia[p].add(xt.mul(ia_eff).mul(xup[i]))
      pa[p] = pa[p].add(xt.apply(pa_eff))
    }
    i = i - 1
  }
  let a = Array::make(n, SpatialVec::zero())
  let qdd = Array::make(n, 0.0)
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
    let a_parent = if link.parent < 0 { a_grav } else { a[link.parent] }
    let a_prime = xup[i].apply(a_parent).add(c[i])
    qdd[i] = d_inv[i] * (u_sc[i] - u_vec[i].dot(a_prime))
    a[i] = a_prime.add(link.axis.scale(qdd[i]))
  }
  qdd
}

///|
/// Computes the 3xN world-frame centre-of-mass position Jacobian `J_com(q)`
/// mapping generalized velocities `qd` to linear CoM velocity `v_com`.
pub fn FeatherstoneModel::com_jacobian(
  self : FeatherstoneModel,
  q : Array[Double],
) -> @vec.NDArray {
  let n = self.links.length()
  let j_com = @spec.mzeros(3, n)
  let (total_mass, _, _) = self.centroidal_momentum(q, Array::make(n, 0.0))
  if total_mass <= 1.0e-15 {
    return j_com
  }
  let cmm = self.centroidal_momentum_matrix(q)
  let inv_m = 1.0 / total_mass
  for r in 0..<3 {
    for c in 0..<n {
      @spec.mset(j_com, r, c, @spec.mget(cmm, r + 3, c) * inv_m)
    }
  }
  j_com
}

///|
/// Constructs a 6-DoF free-flyer floating-base `FeatherstoneModel` using
/// 3 virtual prismatic (`x, y, z`) and 3 virtual revolute (`rx, ry, rz`) joints
/// carrying `base_inertia`, with all `children` parent indices shifted onto the
/// floating base (original `parent: -1` attaches to link `5`).
pub fn FeatherstoneModel::floating_base(
  base_inertia : SpatialMat,
  children : Array[BodyLink],
  gravity~ : (Double, Double, Double) = (0.0, 0.0, -9.80665),
) -> FeatherstoneModel {
  let zero_i = SpatialMat::identity()
  let massless = SpatialMat::{ m: FixedArray::make(36, 0.0), }
  ignore(zero_i)
  let links : Array[BodyLink] = [
    {
      parent: -1,
      axis: SpatialVec::new(0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
      pos: (0.0, 0.0, 0.0),
      inertia: massless,
    },
    {
      parent: 0,
      axis: SpatialVec::new(0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
      pos: (0.0, 0.0, 0.0),
      inertia: massless,
    },
    {
      parent: 1,
      axis: SpatialVec::new(0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
      pos: (0.0, 0.0, 0.0),
      inertia: massless,
    },
    {
      parent: 2,
      axis: SpatialVec::new(1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
      pos: (0.0, 0.0, 0.0),
      inertia: massless,
    },
    {
      parent: 3,
      axis: SpatialVec::new(0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
      pos: (0.0, 0.0, 0.0),
      inertia: massless,
    },
    {
      parent: 4,
      axis: SpatialVec::new(0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
      pos: (0.0, 0.0, 0.0),
      inertia: base_inertia,
    },
  ]
  for child in children {
    let parent = if child.parent < 0 { 5 } else { child.parent + 6 }
    links.push({
      parent,
      axis: child.axis,
      pos: child.pos,
      inertia: child.inertia,
    })
  }
  FeatherstoneModel::new(links, gravity~)
}
