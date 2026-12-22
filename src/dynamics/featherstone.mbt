// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Featherstone O(N) spatial rigid-body dynamics for open kinematic chains:
// 6D Plucker motion/force algebra (`[wx, wy, wz, vx, vy, vz]`), recursive
// Newton-Euler inverse dynamics (`rnea`), composite rigid-body mass matrix
// (`crba`), and articulated-body forward dynamics (`aba`).

///|
/// 6D spatial vector in Featherstone ordering `[wx, wy, wz, vx, vy, vz]`
/// (angular/moment top 3, linear/force bottom 3).
#derive(Eq, Debug)
pub(all) struct SpatialVec {
  data : FixedArray[Double]
}

///|
/// Zero 6D spatial vector.
pub fn SpatialVec::zero() -> SpatialVec {
  { data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], }
}

///|
/// Constructs a 6D spatial vector from `(wx, wy, wz, vx, vy, vz)`.
pub fn SpatialVec::new(
  w0 : Double,
  w1 : Double,
  w2 : Double,
  v0 : Double,
  v1 : Double,
  v2 : Double,
) -> SpatialVec {
  { data: [w0, w1, w2, v0, v1, v2], }
}

///|
/// Adds two 6D spatial vectors.
pub fn SpatialVec::add(self : SpatialVec, other : SpatialVec) -> SpatialVec {
  let d = FixedArray::makei(6, fn(i) { self.data[i] + other.data[i] })
  { data: d, }
}

///|
/// Subtracts two 6D spatial vectors.
pub fn SpatialVec::sub(self : SpatialVec, other : SpatialVec) -> SpatialVec {
  let d = FixedArray::makei(6, fn(i) { self.data[i] - other.data[i] })
  { data: d, }
}

///|
/// Scales a 6D spatial vector by `s`.
pub fn SpatialVec::scale(self : SpatialVec, s : Double) -> SpatialVec {
  let d = FixedArray::makei(6, fn(i) { self.data[i] * s })
  { data: d, }
}

///|
/// Dual dot product between motion and force spatial vectors.
pub fn SpatialVec::dot(self : SpatialVec, other : SpatialVec) -> Double {
  let mut s = 0.0
  for i in 0..<6 {
    s = s + self.data[i] * other.data[i]
  }
  s
}

///|
/// Spatial motion cross product `v x m`.
pub fn cross_m(v : SpatialVec, m : SpatialVec) -> SpatialVec {
  let w0 = v.data[0]
  let w1 = v.data[1]
  let w2 = v.data[2]
  let v0 = v.data[3]
  let v1 = v.data[4]
  let v2 = v.data[5]
  let mw0 = m.data[0]
  let mw1 = m.data[1]
  let mw2 = m.data[2]
  let mv0 = m.data[3]
  let mv1 = m.data[4]
  let mv2 = m.data[5]
  {
    data: [
      w1 * mw2 - w2 * mw1,
      w2 * mw0 - w0 * mw2,
      w0 * mw1 - w1 * mw0,
      v1 * mw2 - v2 * mw1 + w1 * mv2 - w2 * mv1,
      v2 * mw0 - v0 * mw2 + w2 * mv0 - w0 * mv2,
      v0 * mw1 - v1 * mw0 + w0 * mv1 - w1 * mv0,
    ],
  }
}

///|
/// Spatial force cross product `v x* f`.
pub fn cross_f(v : SpatialVec, f : SpatialVec) -> SpatialVec {
  let w0 = v.data[0]
  let w1 = v.data[1]
  let w2 = v.data[2]
  let v0 = v.data[3]
  let v1 = v.data[4]
  let v2 = v.data[5]
  let n0 = f.data[0]
  let n1 = f.data[1]
  let n2 = f.data[2]
  let f0 = f.data[3]
  let f1 = f.data[4]
  let f2 = f.data[5]
  {
    data: [
      w1 * n2 - w2 * n1 + v1 * f2 - v2 * f1,
      w2 * n0 - w0 * n2 + v2 * f0 - v0 * f2,
      w0 * n1 - w1 * n0 + v0 * f1 - v1 * f0,
      w1 * f2 - w2 * f1,
      w2 * f0 - w0 * f2,
      w0 * f1 - w1 * f0,
    ],
  }
}

///|
/// 6x6 row-major spatial matrix (for Plucker transforms and spatial inertias).
#derive(Eq, Debug)
pub(all) struct SpatialMat {
  m : FixedArray[Double]
}

///|
/// Identity 6x6 spatial matrix.
pub fn SpatialMat::identity() -> SpatialMat {
  let m = FixedArray::make(36, 0.0)
  for i in 0..<6 {
    m[i * 6 + i] = 1.0
  }
  { m, }
}

///|
/// Multiplies a 6x6 spatial matrix by a 6D spatial vector.
pub fn SpatialMat::apply(self : SpatialMat, v : SpatialVec) -> SpatialVec {
  let out = FixedArray::make(6, 0.0)
  for i in 0..<6 {
    let mut s = 0.0
    for j in 0..<6 {
      s = s + self.m[i * 6 + j] * v.data[j]
    }
    out[i] = s
  }
  { data: out, }
}

///|
/// Multiplies two 6x6 spatial matrices.
pub fn SpatialMat::mul(self : SpatialMat, other : SpatialMat) -> SpatialMat {
  let out = FixedArray::make(36, 0.0)
  for i in 0..<6 {
    for k in 0..<6 {
      let aik = self.m[i * 6 + k]
      if aik != 0.0 {
        for j in 0..<6 {
          out[i * 6 + j] = out[i * 6 + j] + aik * other.m[k * 6 + j]
        }
      }
    }
  }
  { m: out, }
}

///|
/// Adds two 6x6 spatial matrices.
pub fn SpatialMat::add(self : SpatialMat, other : SpatialMat) -> SpatialMat {
  let out = FixedArray::makei(36, fn(i) { self.m[i] + other.m[i] })
  { m: out, }
}

///|
/// Subtracts two 6x6 spatial matrices.
pub fn SpatialMat::sub(self : SpatialMat, other : SpatialMat) -> SpatialMat {
  let out = FixedArray::makei(36, fn(i) { self.m[i] - other.m[i] })
  { m: out, }
}

///|
/// Transpose of a 6x6 spatial matrix.
pub fn SpatialMat::transpose(self : SpatialMat) -> SpatialMat {
  let out = FixedArray::make(36, 0.0)
  for i in 0..<6 {
    for j in 0..<6 {
      out[j * 6 + i] = self.m[i * 6 + j]
    }
  }
  { m: out, }
}

///|
/// Spatial motion transform `X` from parent frame to child frame given rotation
/// `rot` (child-from-parent 3x3 row-major `E`) and child origin `r` in parent frame:
/// `X = [[E, 0], [-E [r]x, E]]`.
fn plucker_x(
  rot : Array[Double],
  rx : Double,
  ry : Double,
  rz : Double,
) -> SpatialMat {
  let out = FixedArray::make(36, 0.0)
  // Upper-left E and lower-right E
  for i in 0..<3 {
    for j in 0..<3 {
      out[i * 6 + j] = rot[i * 3 + j]
      out[(i + 3) * 6 + (j + 3)] = rot[i * 3 + j]
    }
  }
  // [r]x
  let skew = [0.0, -rz, ry, rz, 0.0, -rx, -ry, rx, 0.0]
  // Lower-left = -E * [r]x
  for i in 0..<3 {
    for j in 0..<3 {
      let mut s = 0.0
      for k in 0..<3 {
        s = s + rot[i * 3 + k] * skew[k * 3 + j]
      }
      out[(i + 3) * 6 + j] = -s
    }
  }
  { m: out, }
}

///|
/// Spatial transform `X^T` mapping forces from child frame to parent frame:
/// matches `X_child_from_parent^*_inv = X_child_from_parent^T`.
fn plucker_force_to_parent(x : SpatialMat) -> SpatialMat {
  x.transpose()
}

///|
/// 6x6 spatial rigid-body inertia around link origin from mass, COM `(cx, cy, cz)`,
/// and diagonal inertia `(ixx, iyy, izz)` about the COM.
pub fn spatial_inertia(
  mass : Double,
  cx : Double,
  cy : Double,
  cz : Double,
  ixx : Double,
  iyy : Double,
  izz : Double,
) -> SpatialMat {
  // I = [[I_c - m c_x c_x, m c_x], [-m c_x, m I_3]]
  let cx_m = [0.0, -cz, cy, cz, 0.0, -cx, -cy, cx, 0.0]
  let out = FixedArray::make(36, 0.0)
  for i in 0..<3 {
    for j in 0..<3 {
      let mut cc = 0.0
      for k in 0..<3 {
        cc = cc + cx_m[i * 3 + k] * cx_m[k * 3 + j]
      }
      let ic = if i == j {
        if i == 0 {
          ixx
        } else if i == 1 {
          iyy
        } else {
          izz
        }
      } else {
        0.0
      }
      out[i * 6 + j] = ic - mass * cc
      out[i * 6 + (j + 3)] = mass * cx_m[i * 3 + j]
      out[(i + 3) * 6 + j] = -mass * cx_m[i * 3 + j]
    }
    out[(i + 3) * 6 + (i + 3)] = mass
  }
  { m: out, }
}

///|
/// Single link in a Featherstone serial/tree kinematic chain (parent index `-1` for base).
pub(all) struct BodyLink {
  parent : Int32
  /// Joint axis in local link frame (unit screw, e.g. `(0, 0, 1, 0, 0, 0)` for revolute Z).
  axis : SpatialVec
  /// Constant translation from parent origin to this joint in parent frame.
  pos : (Double, Double, Double)
  /// Link spatial inertia in its own frame.
  inertia : SpatialMat
}

///|
/// Serial or tree rigid-body dynamics model.
pub(all) struct FeatherstoneModel {
  links : Array[BodyLink]
  gravity : (Double, Double, Double)
}

///|
/// Constructs a `FeatherstoneModel` with default downward gravity `(0, 0, -9.80665)`.
pub fn FeatherstoneModel::new(
  links : Array[BodyLink],
  gravity~ : (Double, Double, Double) = (0.0, 0.0, -9.80665),
) -> FeatherstoneModel {
  { links, gravity, }
}

///|
/// Builds the parent-to-child spatial motion transform `X_i` for joint angle `q_i`.
fn link_transform(link : BodyLink, q_i : Double) -> SpatialMat {
  let r_p_to_c = @lie.So3::exp(
    -link.axis.data[0] * q_i,
    -link.axis.data[1] * q_i,
    -link.axis.data[2] * q_i,
  )
  let px = link.pos.0 + link.axis.data[3] * q_i
  let py = link.pos.1 + link.axis.data[4] * q_i
  let pz = link.pos.2 + link.axis.data[5] * q_i
  plucker_x(r_p_to_c.matrix(), px, py, pz)
}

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
  // Forward pass: velocities, accelerations, net forces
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
  // Backward pass: project spatial forces onto joint axes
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
  // Pass 1: velocities and bias forces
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
  // Pass 2: articulated inertias and bias forces backward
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
  // Pass 3: accelerations forward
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
  let mut r_world = @lie.So3::identity()
  let mut p_world = (0.0, 0.0, 0.0)
  let rs : Array[@lie.So3] = []
  let ps : Array[(Double, Double, Double)] = []
  for i in 0..<n {
    let link = self.links[i]
    let vj = link.axis.scale(qd[i])
    let px = link.pos.0 + link.axis.data[3] * q[i]
    let py = link.pos.1 + link.axis.data[4] * q[i]
    let pz = link.pos.2 + link.axis.data[5] * q[i]
    if link.parent < 0 {
      v[i] = vj
      r_world = @lie.So3::exp(
        link.axis.data[0] * q[i],
        link.axis.data[1] * q[i],
        link.axis.data[2] * q[i],
      )
      p_world = (px, py, pz)
    } else {
      let p = link.parent
      v[i] = xup[i].apply(v[p]).add(vj)
      let dp = rs[p].act(px, py, pz)
      p_world = (ps[p].0 + dp.0, ps[p].1 + dp.1, ps[p].2 + dp.2)
      r_world = rs[p].compose(
        @lie.So3::exp(
          link.axis.data[0] * q[i],
          link.axis.data[1] * q[i],
          link.axis.data[2] * q[i],
        ),
      )
    }
    rs.push(r_world)
    ps.push(p_world)
    ke = ke + 0.5 * v[i].dot(link.inertia.apply(v[i]))
    let mass = link.inertia.m[35]
    if mass > 0.0 {
      // m[11] = -m*cx, m[5] = +m*cy, m[4] = -m*cz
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
