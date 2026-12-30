// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Tests for CARE, HOCBF-CLF-QP, and RTI-NMPC.

///|
test "care solves continuous scalar algebraic Riccati equation" {
  // x' = -x + u, q = 3, r = 1 => -2p - p^2 + 3 = 0 => p = 1, k = 1
  let sol = @control.care(
    a=@spec.mof([[-1.0]]),
    b=@spec.mof([[1.0]]),
    q=@spec.mof([[3.0]]),
    r=@spec.mof([[1.0]]),
  )
  assert_true((@spec.mget(sol.cost, 0, 0) - 1.0).abs() < 1.0e-8)
  assert_true((@spec.mget(sol.gain, 0, 0) - 1.0).abs() < 1.0e-8)
}

///|
test "hocbf_clf_filter enforces multi-obstacle safety barrier bounds" {
  let u = @control.hocbf_clf_filter(
    nominal=@spec.vof([5.0]),
    constraints=[
      { gradient: @spec.vof([-1.0]), drift: 0.0, barrier: 0.5, alpha: 2.0, },
      { gradient: @spec.vof([-1.0]), drift: 0.0, barrier: 1.5, alpha: 2.0, },
    ],
    lower=@spec.vof([-10.0]),
    upper=@spec.vof([10.0]),
  )
  // First barrier forces -u + 1.0 >= 0 => u <= 1.0
  assert_true(@spec.vget(u, 0) <= 1.0 + 1.0e-4)
  assert_true(@spec.vget(u, 0) >= 1.0 - 1.0e-2)
}

///|
struct IntegratorPlant {}

///|
impl @spec.Model for IntegratorPlant with fn step(_self, x, u, dt) {
  @spec.vof([@spec.vget(x, 0) + dt * @spec.vget(u, 0)])
}

///|
impl @spec.Model for IntegratorPlant with fn observe(_self, x) {
  @spec.vclone(x)
}

///|
extend IntegratorPlant with @spec.Model::{step}

///|
test "nmpc drives scalar integrator toward target within bounds" {
  let plant : IntegratorPlant = IntegratorPlant::{ }
  let ctrl = @control.Nmpc::new(
    model=plant,
    state_weight=@spec.mof([[4.0]]),
    input_weight=@spec.mof([[0.1]]),
    config={
      horizon: 5,
      dt: 0.1,
      iterations: 200,
      input: { low: -2.0, high: 2.0, },
      tolerance: 1.0e-7,
    },
  )
  let mut x = @spec.vof([0.0])
  let target = @spec.vof([1.0])
  for _ in 0..<20 {
    let u = ctrl.control(state=x, target~)
    assert_true(@spec.vget(u, 0) >= -2.0 - 1.0e-4)
    assert_true(@spec.vget(u, 0) <= 2.0 + 1.0e-4)
    x = plant.step(x, u, 0.1)
  }
  assert_true((@spec.vget(x, 0) - 1.0).abs() < 0.1)
}
