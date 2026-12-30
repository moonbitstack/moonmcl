// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 6D Plucker motion/force spatial algebra (`[wx, wy, wz, vx, vy, vz]`),
// rigid-body spatial inertia, and Featherstone tree model definition.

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
  for i in 0..<3 {
    for j in 0..<3 {
      out[i * 6 + j] = rot[i * 3 + j]
      out[(i + 3) * 6 + (j + 3)] = rot[i * 3 + j]
    }
  }
  let skew = [0.0, -rz, ry, rz, 0.0, -rx, -ry, rx, 0.0]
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
/// Spatial transform `X^T` mapping forces from child frame to parent frame.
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
