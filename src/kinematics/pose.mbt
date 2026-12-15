// Rigid-body SE(3) poses backed by double-precision `@math64.Vec3`, `@math64.Quat`,
// `@math64.DualQuat`, and `@math64.Mat4`.

///|
/// Double-precision 3D rigid-body pose (`SE(3)`): translation + unit quaternion.
#derive(Eq, Debug)
pub(all) struct Pose3 {
  position : @math64.Vec3
  orientation : @math64.Quat
}

///|
/// Identity pose at the origin with unit orientation.
pub fn Pose3::identity() -> Pose3 {
  { position: @math64.Vec3::zero(), orientation: @math64.Quat::identity(), }
}

///|
/// Construct a `Pose3`, normalizing `orientation` to unit length.
pub fn Pose3::new(position : @math64.Vec3, orientation : @math64.Quat) -> Pose3 {
  { position, orientation: orientation.normalize(), }
}

///|
/// Pure translation pose with identity rotation.
pub fn Pose3::from_translation(position : @math64.Vec3) -> Pose3 {
  { position, orientation: @math64.Quat::identity(), }
}

///|
/// Construct a `Pose3` from `position` and an axis-angle rotation.
pub fn Pose3::from_axis_angle(
  position : @math64.Vec3,
  axis : @math64.Vec3,
  angle : Double,
) -> Pose3 {
  {
    position,
    orientation: @math64.Quat::from_axis_angle(axis.normalize(), angle),
  }
}

///|
/// Construct a `Pose3` from `position` and intrinsic Z-Y-X (`yaw`, `pitch`, `roll`) radians.
pub fn Pose3::from_rpy(
  position : @math64.Vec3,
  roll : Double,
  pitch : Double,
  yaw : Double,
) -> Pose3 {
  let qz = @math64.Quat::from_axis_angle(@math64.Vec3::unit_z(), yaw)
  let qy = @math64.Quat::from_axis_angle(@math64.Vec3::unit_y(), pitch)
  let qx = @math64.Quat::from_axis_angle(@math64.Vec3::unit_x(), roll)
  { position, orientation: qz.mul(qy).mul(qx).normalize(), }
}

///|
/// Rigid-body composition (`self * other`): applies `other` in `self`'s local frame.
pub fn Pose3::compose(self : Pose3, other : Pose3) -> Pose3 {
  {
    position: self.position.add(self.orientation.rotate(other.position)),
    orientation: self.orientation.mul(other.orientation).normalize(),
  }
}

///|
/// Inverse rigid-body transform (`self^-1`).
pub fn Pose3::inverse(self : Pose3) -> Pose3 {
  let inv_q = self.orientation.conjugate().normalize()
  { position: inv_q.rotate(self.position).neg(), orientation: inv_q, }
}

///|
/// Transform a 3D point `p` from local coordinates to world coordinates.
pub fn Pose3::transform_point(self : Pose3, p : @math64.Vec3) -> @math64.Vec3 {
  self.position.add(self.orientation.rotate(p))
}

///|
/// Rotate a free 3D vector `v` without applying translation.
pub fn Pose3::rotate_vector(self : Pose3, v : @math64.Vec3) -> @math64.Vec3 {
  self.orientation.rotate(v)
}

///|
/// Linearly interpolate translation and SLERP orientation by `t` in `[0, 1]`.
pub fn Pose3::interpolate(self : Pose3, other : Pose3, t : Double) -> Pose3 {
  {
    position: self.position.lerp(other.position, t),
    orientation: self.orientation.slerp(other.orientation, t).normalize(),
  }
}

///|
/// Convert this pose into a `@math64.DualQuat`.
pub fn Pose3::to_dual_quat(self : Pose3) -> @math64.DualQuat {
  @math64.DualQuat::from_rotation_translation(self.orientation, self.position)
}

///|
/// Convert this pose into a 4x4 `@math64.Mat4` rigid transform.
pub fn Pose3::to_mat4(self : Pose3) -> @math64.Mat4 {
  self.to_dual_quat().to_mat4()
}

///|
/// Convert this pose into a 4x4 row-major `@linear.Mat` homogeneous matrix.
pub fn Pose3::to_se3_mat(self : Pose3) -> @linear.Mat {
  let r = self.orientation.to_mat3()
  let out = @linear.Mat::zeros(4, 4)
  for row in 0..<3 {
    for col in 0..<3 {
      out.set(row, col, r.get(row, col))
    }
  }
  out.set(0, 3, self.position.x)
  out.set(1, 3, self.position.y)
  out.set(2, 3, self.position.z)
  out.set(3, 3, 1.0)
  out
}

///|
/// Pack as a 7-element `@linear.Vec` `[x, y, z, qx, qy, qz, qw]`.
pub fn Pose3::to_vec(self : Pose3) -> @linear.Vec {
  @linear.Vec::of([
    self.position.x,
    self.position.y,
    self.position.z,
    self.orientation.x,
    self.orientation.y,
    self.orientation.z,
    self.orientation.w,
  ])
}

///|
/// Unpack a 7-element `@linear.Vec` `[x, y, z, qx, qy, qz, qw]` into a normalized `Pose3`.
pub fn Pose3::from_vec(v : @linear.Vec) -> Pose3 raise @linear.Refused {
  if v.len() != 7 {
    raise @linear.Refused::Dimension(got=v.len(), want=7)
  }
  let q = @math64.Quat::new(v.get(3), v.get(4), v.get(5), v.get(6))
  let norm = q.length()
  if norm <= 1.0e-12 {
    raise @linear.Refused::Empty
  }
  {
    position: @math64.Vec3::new(v.get(0), v.get(1), v.get(2)),
    orientation: q.normalize(),
  }
}

///|
/// Sign-invariant pose comparison within tolerance `eps` (`q` and `-q` represent the same rotation).
pub fn Pose3::approx(
  self : Pose3,
  other : Pose3,
  eps~ : Double = 1.0e-9,
) -> Bool {
  self.position.approx(other.position, eps~) &&
  (
    self.orientation.approx(other.orientation, eps~) ||
    self.orientation.approx(other.orientation.neg(), eps~)
  )
}
