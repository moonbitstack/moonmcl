// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// CHOMP covariant gradient smoother and BIT* batch-informed planner tests.

///|
test "chomp pushes a colliding straight line outside a circular obstacle while fixing endpoints" {
  // Obstacle centered at (0.0, 0.0) with radius 0.5
  let sdf = fn(p : @vec.NDArray) -> Double {
    let x = @spec.vget(p, 0)
    let y = @spec.vget(p, 1)
    (x * x + y * y).sqrt() - 0.5
  }
  // Start slightly off-axis so the gradient breaks symmetry upward
  let n = 11
  let init : Array[@vec.NDArray] = Array::makei(n, fn(i) {
    let t = i.to_double() / (n - 1).to_double()
    let x = -2.0 + 4.0 * t
    let y = if i == 0 || i == n - 1 { 0.0 } else { 0.05 }
    @spec.vof([x, y])
  })
  let mut min_before = 1.0e9
  for p in init {
    let d = sdf(p)
    if d < min_before {
      min_before = d
    }
  }
  let smoothed = @planning.chomp(
    init,
    sdf,
    clearance=0.4,
    obs_weight=8.0,
    step_size=0.05,
    iterations=120,
  )
  assert_eq(smoothed.length(), n)
  // Endpoints strictly preserved
  assert_true(@spec.vapprox(smoothed[0], init[0], tolerance=1.0e-12))
  assert_true(@spec.vapprox(smoothed[n - 1], init[n - 1], tolerance=1.0e-12))
  let mut min_after = 1.0e9
  for p in smoothed {
    let d = sdf(p)
    if d < min_after {
      min_after = d
    }
  }
  assert_true(min_before < 0.0)
  assert_true(min_after > min_before + 0.5)
  assert_true(min_after > 0.0)
}

///|
test "BitStar finds a valid collision-free path through the corridor gap" {
  let space : &@spec.Space = Corridor::{ extent: 1.0, }
  let validity : &@spec.Validity = Corridor::{ extent: 1.0, }
  let planner : &@spec.Planner = @planning.BitStar::new(
    space~,
    validity~,
    batch_size=40,
    radius=0.6,
    seed=7,
  )
  let path = planner.plan(@spec.vof([-0.8, 0.0]), @spec.vof([0.8, 0.0]), {
    iterations: 400,
    seconds: None,
  })
  assert_true(path.length() >= 2)
  assert_true(path_is_free(validity, space, path))
  assert_true(close(@spec.vget(path[0], 0), -0.8))
  assert_true(close(@spec.vget(path[path.length() - 1], 0), 0.8))
}
