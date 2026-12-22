// The three discretisation rules against SciPy's `cont2discrete`.

///|
fn discrete_mat(
  values : Array[Double],
  rows : Int32,
  cols : Int32,
) -> @vec.NDArray {
  let matrix = @spec.mzeros(rows, cols)
  for i in 0..<rows {
    for j in 0..<cols {
      @spec.mset(matrix, i, j, values[i * cols + j])
    }
  }
  matrix
}

///|
fn discrete_close(
  actual : @vec.NDArray,
  expected : Array[Double],
  rows : Int32,
  cols : Int32,
  tolerance : Double,
) -> Bool {
  if @spec.mrows(actual) != rows || @spec.mcols(actual) != cols {
    return false
  }
  for i in 0..<rows {
    for j in 0..<cols {
      let want = expected[i * cols + j]
      if (@spec.mget(actual, i, j) - want).abs() >
        tolerance * (1.0 + want.abs()) {
        return false
      }
    }
  }
  true
}

///|
fn discretized(
  case : DiscretizeCase,
  rule : @spec.Discretize,
) -> @spec.StateSpace raise @spec.Refused {
  let plant = @spec.StateSpace::continuous(
    a=discrete_mat(case.a, case.n, case.n),
    b=discrete_mat(case.b, case.n, case.m),
    c=@spec.meye(case.n),
    d=@spec.mzeros(case.n, case.m),
  )
  plant.discretize(dt=case.dt, discretize=rule)
}

///|
test "zero order hold matches the reference pair" {
  let cases = discretize_cases()
  assert_eq(cases.length() >= 18, true)
  for case in cases {
    let held = discretized(case, @spec.Zoh)
    assert_eq(discrete_close(held.a, case.zoh_a, case.n, case.n, 1.0e-12), true)
    assert_eq(discrete_close(held.b, case.zoh_b, case.n, case.m, 1.0e-12), true)
  }
}

///|
test "tustin matches the reference pair" {
  for case in discretize_cases() {
    let mapped = discretized(case, @spec.Tustin)
    assert_eq(
      discrete_close(mapped.a, case.tustin_a, case.n, case.n, 1.0e-12),
      true,
    )
    assert_eq(
      discrete_close(mapped.b, case.tustin_b, case.n, case.m, 1.0e-12),
      true,
    )
  }
}

///|
test "forward euler matches the reference pair" {
  for case in discretize_cases() {
    let stepped = discretized(case, @spec.ForwardEuler)
    assert_eq(
      discrete_close(stepped.a, case.euler_a, case.n, case.n, 1.0e-12),
      true,
    )
    assert_eq(
      discrete_close(stepped.b, case.euler_b, case.n, case.m, 1.0e-12),
      true,
    )
  }
}

///|
test "a discrete record keeps its period and refuses another" {
  let cases = discretize_cases()
  let case = cases[0]
  let held = discretized(case, @spec.Zoh)
  let again = held.discretize(dt=case.dt)
  assert_eq(again.is_discrete(), true)
  assert_eq(discrete_close(again.a, case.zoh_a, case.n, case.n, 1.0e-12), true)
  let resampled = try {
    let _ = held.discretize(dt=case.dt * 2.0)
    false
  } catch {
    @spec.Refused::Range(_) => true
    _ => false
  }
  assert_eq(resampled, true)
}

///|
test "a period that is not positive is refused" {
  let case = discretize_cases()[0]
  let plant = @spec.StateSpace::continuous(
    a=discrete_mat(case.a, case.n, case.n),
    b=discrete_mat(case.b, case.n, case.m),
    c=@spec.meye(case.n),
    d=@spec.mzeros(case.n, case.m),
  )
  for bad in [0.0, -0.1] {
    let refused = try {
      let _ = plant.discretize(dt=bad)
      false
    } catch {
      @spec.Refused::Range(_) => true
      _ => false
    }
    assert_eq(refused, true)
  }
}

///|
test "a pole inside the circle stays there under hold and tustin" {
  let plant = @spec.StateSpace::continuous(
    a=@spec.mof([[-20.0]]),
    b=@spec.mof([[1.0]]),
    c=@spec.mof([[1.0]]),
    d=@spec.mof([[0.0]]),
  )
  let dt = 0.5
  let exact = @math.exp(-20.0 * dt)
  let held = plant.discretize(dt~, discretize=@spec.Zoh)
  let tustin = plant.discretize(dt~, discretize=@spec.Tustin)
  let euler = plant.discretize(dt~, discretize=@spec.ForwardEuler)
  assert_eq((@spec.mget(held.a, 0, 0) - exact).abs() < 1.0e-12, true)
  assert_eq(@spec.mget(tustin.a, 0, 0).abs() < 1.0, true)
  assert_eq(@spec.mget(euler.a, 0, 0).abs() > 1.0, true)
  assert_eq(
    (@spec.mget(held.b, 0, 0) - (1.0 - exact) / 20.0).abs() < 1.0e-12,
    true,
  )
  assert_eq((@spec.mget(euler.b, 0, 0) - dt).abs() < 1.0e-12, true)
}
