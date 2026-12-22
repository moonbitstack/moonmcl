///|
test "Pose3 satisfies SE(3) group inverse and composition axioms" {
  let p1 = @kinematics.Pose3::from_rpy(
    @math64.Vec3::new(1.0, -2.0, 3.0),
    0.25,
    -0.4,
    1.1,
  )
  let p2 = @kinematics.Pose3::from_axis_angle(
    @math64.Vec3::new(-0.5, 2.5, 0.75),
    @math64.Vec3::new(1.0, 1.0, 0.0),
    0.7,
  )
  let id = @kinematics.Pose3::identity()
  assert_true(p1.compose(p1.inverse()).approx(id))
  assert_true(p1.inverse().compose(p1).approx(id))

  let pt = @math64.Vec3::new(0.4, -1.2, 2.3)
  assert_true(
    p1
    .compose(p2)
    .transform_point(pt)
    .approx(p1.transform_point(p2.transform_point(pt))),
  )
}

///|
test "Pose3::from_rpy, DualQuat, Mat4, and SE(3) Mat agree on point transformation" {
  let half_pi = @math.PI * 0.5
  let yaw90 = @kinematics.Pose3::from_rpy(
    @math64.Vec3::new(2.0, 3.0, 4.0),
    0.0,
    0.0,
    half_pi,
  )
  let v = @math64.Vec3::new(1.0, 0.0, 0.0)
  let rot_v = yaw90.rotate_vector(v)
  assert_true(rot_v.approx(@math64.Vec3::new(0.0, 1.0, 0.0), eps=1.0e-12))

  let p_world = yaw90.transform_point(@math64.Vec3::new(1.0, 2.0, -1.0))
  assert_true(
    p_world.approx(
      yaw90.to_dual_quat().transform_point(@math64.Vec3::new(1.0, 2.0, -1.0)),
      eps=1.0e-12,
    ),
  )
  assert_true(
    p_world.approx(
      yaw90.to_mat4().transform_point(@math64.Vec3::new(1.0, 2.0, -1.0)),
      eps=1.0e-12,
    ),
  )

  let se3 = yaw90.to_se3_mat()
  let hom = @spec.vof([1.0, 2.0, -1.0, 1.0])
  let res = @spec.mapply(se3, hom)
  assert_true(
    @math64.Vec3::new(
      @spec.vget(res, 0),
      @spec.vget(res, 1),
      @spec.vget(res, 2),
    ).approx(p_world, eps=1.0e-12),
  )
}

///|
test "Pose3::interpolate, to_vec/from_vec, and sign-invariant approx" {
  let a = @kinematics.Pose3::identity()
  let b = @kinematics.Pose3::from_rpy(
    @math64.Vec3::new(2.0, 0.0, 0.0),
    0.0,
    0.0,
    @math.PI * 0.5,
  )
  let mid = a.interpolate(b, 0.5)
  let expected = @kinematics.Pose3::from_rpy(
    @math64.Vec3::new(1.0, 0.0, 0.0),
    0.0,
    0.0,
    @math.PI * 0.25,
  )
  assert_true(mid.approx(expected, eps=1.0e-12))

  let packed = b.to_vec()
  let unpacked = @kinematics.Pose3::from_vec(packed)
  assert_true(unpacked.approx(b, eps=1.0e-12))

  let flipped = @kinematics.Pose3::{
    position: b.position,
    orientation: b.orientation.neg(),
  }
  assert_true(b.approx(flipped, eps=1.0e-12))

  let bad_dim : Result[@kinematics.Pose3, @spec.Refused] = Ok(
    @kinematics.Pose3::from_vec(@spec.vof([1.0, 2.0])),
  ) catch {
    e => Err(e)
  }
  assert_true(bad_dim is Err(Dimension(_)))

  let zero_q : Result[@kinematics.Pose3, @spec.Refused] = Ok(
    @kinematics.Pose3::from_vec(@spec.vof([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])),
  ) catch {
    e => Err(e)
  }
  assert_true(zero_q is Err(Empty))
}
