///|
/// SE(3) rigid-body transforms with `@kinematics.Pose3` (`moonmath/f64` + `DualQuat`/`Mat4`/SE(3) `Mat`).
///
///     moon run src/examples/07-pose3 --target native
#coverage.skip
fn main raise {
  let half_pi = @math.PI * 0.5
  let p1 = @kinematics.Pose3::from_rpy(
    @f64.Vec3::new(2.0, 0.0, 0.0),
    0.0,
    0.0,
    half_pi,
  )
  let p2 = @kinematics.Pose3::from_translation(@f64.Vec3::new(0.0, 1.0, 0.0))
  let composed = p1.compose(p2)
  let pt = @f64.Vec3::new(1.0, 0.0, 0.0)
  let world = composed.transform_point(pt)
  let dq_world = composed.to_dual_quat().transform_point(pt)
  let mat_world = composed.to_mat4().transform_point(pt)
  let mid = @kinematics.Pose3::identity().interpolate(p1, 0.5)
  let packed = composed.to_vec()
  let unpacked = @kinematics.Pose3::from_vec(packed)
  println(
    "world=(\{world.x}, \{world.y}, \{world.z}) dq_match=\{world.approx(dq_world)} mat_match=\{world.approx(mat_world)} roundtrip=\{unpacked.approx(composed)} mid_x=\{mid.position.x}",
  )
  ignore(@mctl.Pose3::identity())
}
