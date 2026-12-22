///|
test "solve_mpc_qp agrees with box_qp on interior and bounded QPs" {
  let h = @spec.mof([[2.0, 0.0], [0.0, 4.0]])
  let f = @spec.vof([-2.0, -12.0])
  let lower = @spec.vof([0.0, 0.0])
  let upper = @spec.vof([2.0, 2.0])
  let ref_u = @control.box_qp(h~, f~, lower~, upper~)
  let (opt_u, res) = @control.solve_mpc_qp(h~, f~, lower~, upper~)
  assert_true(res.status == @optspec.OptStatus::Optimal)
  // Unconstrained minimum is (1.0, 3.0); bounded minimum is (1.0, 2.0).
  assert_true((@spec.vget(opt_u, 0) - @spec.vget(ref_u, 0)).abs() < 1.0e-2)
  assert_true((@spec.vget(opt_u, 1) - @spec.vget(ref_u, 1)).abs() < 1.0e-2)
  assert_true((@spec.vget(opt_u, 0) - 1.0).abs() < 1.0e-2)
  assert_true((@spec.vget(opt_u, 1) - 2.0).abs() < 1.0e-2)
}

///|
test "solve_linear_mpc_lp steers integrator toward target within bounds" {
  let a = @spec.mof([[1.0]])
  let b = @spec.mof([[1.0]])
  let state = @spec.vof([0.0])
  let target = @spec.vof([2.5])
  let lower = @spec.vof([-1.0])
  let upper = @spec.vof([1.0])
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
  assert_true((@spec.vget(u0, 0) - 1.0).abs() < 1.0e-6)
}

///|
test "solve_mpc_qp rejects inverted bounds" {
  let h = @spec.mof([[1.0]])
  let f = @spec.vof([0.0])
  let lower = @spec.vof([2.0])
  let upper = @spec.vof([1.0])
  let r : Result[(@vec.NDArray, @optspec.SolveResult), @spec.Refused] = Ok(
    @control.solve_mpc_qp(h~, f~, lower~, upper~),
  ) catch {
    e => Err(e)
  }
  assert_true(r is Err(_))
}
