///|
test "planar_2link_symbolic and symbolic_jacobian_eval match analytical Jacobian" {
  let l1 = 1.5
  let l2 = 0.8
  let (arena, outputs, cse) = @kinematics.planar_2link_symbolic(l1, l2)
  assert_true(cse.outputs.length() == 2)
  assert_true(cse.temps.length() > 0)
  let q1 = 0.4
  let q2 = 0.7
  let env : Map[String, Double] = { "q1": q1, "q2": q2 }
  let x_sym = arena.eval(outputs[0], env)
  let y_sym = arena.eval(outputs[1], env)
  let x_ref = l1 * @math.cos(q1) + l2 * @math.cos(q1 + q2)
  let y_ref = l1 * @math.sin(q1) + l2 * @math.sin(q1 + q2)
  assert_true((x_sym - x_ref).abs() < 1.0e-4)
  assert_true((y_sym - y_ref).abs() < 1.0e-4)

  let (j_mat, sparse) = @kinematics.symbolic_jacobian_eval(
    arena,
    outputs,
    ["q1", "q2"],
    [q1, q2],
  )
  assert_eq(sparse.length(), 4)
  let j00 = -l1 * @math.sin(q1) - l2 * @math.sin(q1 + q2)
  let j01 = -l2 * @math.sin(q1 + q2)
  let j10 = l1 * @math.cos(q1) + l2 * @math.cos(q1 + q2)
  let j11 = l2 * @math.cos(q1 + q2)
  assert_true((@spec.mget(j_mat, 0, 0) - j00).abs() < 1.0e-4)
  assert_true((@spec.mget(j_mat, 0, 1) - j01).abs() < 1.0e-4)
  assert_true((@spec.mget(j_mat, 1, 0) - j10).abs() < 1.0e-4)
  assert_true((@spec.mget(j_mat, 1, 1) - j11).abs() < 1.0e-4)
}
