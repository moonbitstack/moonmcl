// The default numerical Jacobians of the contracts against SciPy's complex-step reference.

///|
/// The same nonlinear plant the generator differentiates.
pub struct Plant {}

///|
pub impl @spec.Model for Plant with fn step(self, x, u, dt) {
  ignore(self)
  @spec.vof([
    @spec.vget(x, 0) +
    dt * (@spec.vget(x, 1) + @spec.vget(u, 0) * @math.sin(@spec.vget(x, 0))),
    @spec.vget(x, 1) +
    dt *
    (
      -0.8 * @spec.vget(x, 0) * @spec.vget(x, 1) +
      @spec.vget(u, 0) * @math.cos(@spec.vget(x, 1))
    ),
  ])
}

///|
pub impl @spec.Model for Plant with fn observe(self, x) {
  ignore(self)
  @spec.vof([
    (@spec.vget(x, 0) * @spec.vget(x, 0) +
    @spec.vget(x, 1) * @spec.vget(x, 1) +
    1.0).sqrt(),
    @math.exp(-0.1 * @spec.vget(x, 0)) * @math.sin(@spec.vget(x, 1)),
  ])
}

///|
pub extend Plant with @spec.Model::{
  step,
  observe,
  step_jacobian,
  observe_jacobian,
}

///|
fn jacobian_close(
  matrix : @vec.NDArray,
  expected : Array[Double],
  rows : Int32,
  columns : Int32,
  tolerance~ : Double = 1.0e-8,
) -> Bool {
  for i in 0..<rows {
    for j in 0..<columns {
      if (@spec.mget(matrix, i, j) - expected[i * columns + j]).abs() >
        tolerance {
        return false
      }
    }
  }
  true
}

///|
test "the default state and measurement Jacobians match the reference" {
  let cases = jacobian_cases()
  assert_eq(cases.length() >= 9, true)
  let plant = Plant::{ }
  for case in cases {
    let x = @spec.vof(case.x)
    let u = @spec.vof(case.u)
    let state = plant.step_jacobian(x, u, case.dt)
    assert_eq(jacobian_close(state, case.step_jacobian, 2, 2), true)
    let measurement = plant.observe_jacobian(x)
    assert_eq(jacobian_close(measurement, case.observe_jacobian, 2, 2), true)
  }
}
