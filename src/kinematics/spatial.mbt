// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// General N-DoF spatial serial manipulator kinematics via Product-of-Exponentials
// (PoE) on SE(3) (`@moonmath/lie.Se3`), with space geometric Jacobian,
// manipulability measure, and joint-limit damped least-squares (LM) IK.

///|
/// Single joint in a PoE spatial serial chain: screw axis in the base frame at
/// home configuration `(vx, vy, vz, wx, wy, wz)` plus joint angle limits.
#derive(Debug)
pub(all) struct SpatialJoint {
  vx : Double
  vy : Double
  vz : Double
  wx : Double
  wy : Double
  wz : Double
  q_min : Double
  q_max : Double
}

///|
/// Revolute joint passing through point `p = (px, py, pz)` along unit axis
/// `w = (wx, wy, wz)` in base frame at zero configuration.
pub fn SpatialJoint::revolute(
  w : (Double, Double, Double),
  p : (Double, Double, Double),
  q_min~ : Double = -3.141592653589793,
  q_max~ : Double = 3.141592653589793,
) -> SpatialJoint {
  // v = -w x p = p x w
  let vx = p.1 * w.2 - p.2 * w.1
  let vy = p.2 * w.0 - p.0 * w.2
  let vz = p.0 * w.1 - p.1 * w.0
  { vx, vy, vz, wx: w.0, wy: w.1, wz: w.2, q_min, q_max, }
}

///|
/// Prismatic joint translating along unit axis `v = (vx, vy, vz)`.
pub fn SpatialJoint::prismatic(
  v : (Double, Double, Double),
  q_min~ : Double = -10.0,
  q_max~ : Double = 10.0,
) -> SpatialJoint {
  { vx: v.0, vy: v.1, vz: v.2, wx: 0.0, wy: 0.0, wz: 0.0, q_min, q_max, }
}

///|
/// Modified Denavit-Hartenberg (Craig) parameters for a single revolute joint.
#derive(Debug)
pub(all) struct DhParam {
  a : Double
  alpha : Double
  d : Double
  theta_offset : Double
  q_min : Double
  q_max : Double
}

///|
/// Constructs a `SpatialArm` from modified DH parameters (Craig convention):
/// `T_{i-1,i} = Rot_x(alpha_i) * Trans_x(a_i) * Rot_z(theta_offset_i + q_i) * Trans_z(d_i)`.
pub fn SpatialArm::from_dh(
  params : Array[DhParam],
) -> SpatialArm raise @spec.Refused {
  if params.length() == 0 {
    raise @spec.Refused::Empty
  }
  let joints : Array[SpatialJoint] = []
  let mut t = @lie.Se3::identity()
  for p in params {
    let rx = @lie.Se3::new(@lie.So3::exp(p.alpha, 0.0, 0.0), 0.0, 0.0, 0.0)
    let tx = @lie.Se3::new(@lie.So3::identity(), p.a, 0.0, 0.0)
    let rz = @lie.Se3::new(
      @lie.So3::exp(0.0, 0.0, p.theta_offset),
      0.0,
      0.0,
      0.0,
    )
    let tz = @lie.Se3::new(@lie.So3::identity(), 0.0, 0.0, p.d)
    t = t.compose(rx).compose(tx).compose(rz).compose(tz)
    let w = t.rotation().act(0.0, 0.0, 1.0)
    let origin = t.translation()
    joints.push(SpatialJoint::revolute(w, origin, q_min=p.q_min, q_max=p.q_max))
  }
  SpatialArm::new(joints, t)
}

///|
/// N-DoF spatial serial manipulator defined by base-frame screw axes `joints`
/// and end-effector home pose `home : @lie.Se3`.
pub struct SpatialArm {
  joints : Array[SpatialJoint]
  home : @lie.Se3
}

///|
/// Constructs a `SpatialArm` from joint screws and home end-effector pose.
pub fn SpatialArm::new(
  joints : Array[SpatialJoint],
  home : @lie.Se3,
) -> SpatialArm raise @spec.Refused {
  if joints.length() == 0 {
    raise @spec.Refused::Empty
  }
  { joints, home, }
}

///|
/// Forward kinematics `T(q) = exp([S_1] q_1) ... exp([S_n] q_n) * M` in `SE(3)`.
pub fn SpatialArm::fk_se3(self : SpatialArm, q : @vec.NDArray) -> @lie.Se3 {
  let mut t = @lie.Se3::identity()
  for i in 0..<self.joints.length() {
    let j = self.joints[i]
    let qi = @spec.vget(q, i)
    let exp_i = @lie.Se3::exp(
      j.vx * qi,
      j.vy * qi,
      j.vz * qi,
      j.wx * qi,
      j.wy * qi,
      j.wz * qi,
    )
    t = t.compose(exp_i)
  }
  t.compose(self.home)
}

///|
/// 6xN space geometric Jacobian (`[vx, vy, vz, wx, wy, wz]` rows, matching
/// `@lie.Se3::adjoint`).
pub fn SpatialArm::space_jacobian(
  self : SpatialArm,
  q : @vec.NDArray,
) -> @vec.NDArray {
  let n = self.joints.length()
  let jac = @spec.mzeros(6, n)
  let mut t = @lie.Se3::identity()
  for i in 0..<n {
    let j = self.joints[i]
    let ad = t.adjoint()
    let s = [j.vx, j.vy, j.vz, j.wx, j.wy, j.wz]
    for r in 0..<6 {
      let mut val = 0.0
      for c in 0..<6 {
        val = val + ad[r * 6 + c] * s[c]
      }
      @spec.mset(jac, r, i, val)
    }
    let qi = @spec.vget(q, i)
    t = t.compose(
      @lie.Se3::exp(
        j.vx * qi,
        j.vy * qi,
        j.vz * qi,
        j.wx * qi,
        j.wy * qi,
        j.wz * qi,
      ),
    )
  }
  jac
}

///|
/// Yoshikawa manipulability measure `sqrt(max(0, det(J * J^T)))`.
pub fn SpatialArm::manipulability(
  self : SpatialArm,
  q : @vec.NDArray,
) -> Double {
  let jac = self.space_jacobian(q)
  let jjt = @spec.mmul(jac, @spec.mtrans(jac))
  let d = @spec.mdet(jjt) catch { _ => 0.0 }
  if d > 0.0 {
    d.sqrt()
  } else {
    0.0
  }
}

///|
/// Damped least-squares (Levenberg-Marquardt) inverse kinematics on `SE(3)`
/// with joint-limit clamping.
pub fn SpatialArm::ik_se3(
  self : SpatialArm,
  target : @lie.Se3,
  seed : @vec.NDArray,
  iterations~ : Int32 = 200,
  damping~ : Double = 0.05,
  tolerance~ : Double = 1.0e-7,
) -> @vec.NDArray raise @spec.Refused {
  let n = self.joints.length()
  if @spec.vlen(seed) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(seed), want=n)
  }
  let q = @spec.vclone(seed)
  let lam2 = damping * damping
  for _it in 0..<iterations {
    let cur = self.fk_se3(q)
    // Space twist error: log(target * cur^-1)
    let err_t = target.compose(cur.inverse())
    let (vx, vy, vz, wx, wy, wz) = err_t.log()
    let err = @spec.vof([vx, vy, vz, wx, wy, wz])
    if @spec.vnorm(err) <= tolerance {
      return q
    }
    let jac = self.space_jacobian(q)
    let jt = @spec.mtrans(jac)
    let sys = @spec.madd(@spec.mmul(jac, jt), @spec.mscale(@spec.meye(6), lam2))
    let dq = @spec.mapply(jt, @spec.msolve_vec(sys, err))
    for i in 0..<n {
      let raw = @spec.vget(q, i) + @spec.vget(dq, i)
      let lo = self.joints[i].q_min
      let hi = self.joints[i].q_max
      let clamped = if raw < lo { lo } else if raw > hi { hi } else { raw }
      @spec.vset(q, i, clamped)
    }
  }
  let final_t = target.compose(self.fk_se3(q).inverse())
  let (vx, vy, vz, wx, wy, wz) = final_t.log()
  let rem = @spec.vnorm(@spec.vof([vx, vy, vz, wx, wy, wz]))
  if rem > tolerance * 10.0 {
    raise @spec.Refused::Exceeded(limit=iterations, got=iterations)
  }
  q
}

///|
pub impl @spec.Kinematics for SpatialArm with fn forward(self, q) {
  let t = self.fk_se3(q)
  let (vx, vy, vz, wx, wy, wz) = t.log()
  @spec.vof([vx, vy, vz, wx, wy, wz])
}

///|
pub impl @spec.Kinematics for SpatialArm with fn inverse(self, x, seed?) {
  let target = @lie.Se3::exp(
    @spec.vget(x, 0),
    @spec.vget(x, 1),
    @spec.vget(x, 2),
    @spec.vget(x, 3),
    @spec.vget(x, 4),
    @spec.vget(x, 5),
  )
  let s = match seed {
    Some(v) => v
    None => @spec.vzeros(self.joints.length())
  }
  self.ik_se3(target, s)
}

///|
pub extend SpatialArm with @spec.Kinematics::{forward, inverse, jacobian}
