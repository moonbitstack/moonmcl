///|
test "solve_mpc_qp_bfgs agrees with box_qp on interior and bounded QPs" {
  let h = @linear.Mat::of([[2.0, 0.0], [0.0, 4.0]])
  let f = @linear.Vec::of([-2.0, -12.0])
  let lower = @linear.Vec::of([0.0, 0.0])
  let upper = @linear.Vec::of([2.0, 2.0])
  let ref_u = @control.box_qp(h~, f~, lower~, upper~)
  let (opt_u, res) = @control.solve_mpc_qp_bfgs(h~, f~, lower~, upper~)
  assert_true(res.status == @optspec.OptStatus::Optimal)
  // Unconstrained minimum is (1.0, 3.0); bounded minimum is (1.0, 2.0).
  assert_true((opt_u.get(0) - ref_u.get(0)).abs() < 1.0e-2)
  assert_true((opt_u.get(1) - ref_u.get(1)).abs() < 1.0e-2)
  assert_true((opt_u.get(0) - 1.0).abs() < 1.0e-2)
  assert_true((opt_u.get(1) - 2.0).abs() < 1.0e-2)
}

///|
test "solve_linear_mpc_lp steers integrator toward target within bounds" {
  let a = @linear.Mat::of([[1.0]])
  let b = @linear.Mat::of([[1.0]])
  let state = @linear.Vec::of([0.0])
  let target = @linear.Vec::of([2.5])
  let lower = @linear.Vec::of([-1.0])
  let upper = @linear.Vec::of([1.0])
  let (u0, res) = @control.solve_linear_mpc_lp(
    a~,
    b~,
    state~,
    target~,
    lower~,
    upper~,
    horizon=4,
  )
  assert_true(res.status == @optspec.OptStatus::Optimal)
  assert_true((u0.get(0) - 1.0).abs() < 1.0e-6)
}

///|
test "solve_mpc_qp_bfgs rejects inverted bounds" {
  let h = @linear.Mat::of([[1.0]])
  let f = @linear.Vec::of([0.0])
  let lower = @linear.Vec::of([2.0])
  let upper = @linear.Vec::of([1.0])
  let r : Result[(@linear.Vec, @optspec.SolveResult), @linear.Refused] = Ok(
    @control.solve_mpc_qp_bfgs(h~, f~, lower~, upper~),
  ) catch {
    e => Err(e)
  }
  assert_true(r is Err(_))
}
