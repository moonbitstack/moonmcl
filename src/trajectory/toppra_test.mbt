// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// TOPP-RA time-optimal path parameterization tests (including positive and
// negative velocity-squared coupling coefficients `b`).

///|
test "toppra respects velocity and acceleration bounds and beats conservative cruise" {
  let n = 41
  let sd_max = 2.0
  let a_max = 4.0
  let bounds : Array[@trajectory.PathBound] = Array::makei(n, fn(_) {
    { sd_max, a: 1.0, b: 0.0, low: -a_max, high: a_max, }
  })
  let prof = @trajectory.toppra(bounds, sd_start=0.0, sd_end=0.0)
  assert_eq(prof.points.length(), n)
  for i in 0..<n {
    let pt = prof.points[i]
    assert_true(pt.sd >= -1.0e-9 && pt.sd <= sd_max + 1.0e-9)
    if i < n - 1 {
      let lhs = bounds[i].a * pt.sdd + bounds[i].b * pt.sd * pt.sd
      assert_true(
        lhs >= bounds[i].low - 1.0e-6 && lhs <= bounds[i].high + 1.0e-6,
      )
    }
  }
  // Bang-cruise-bang theoretical minimum time for L=1, v=2, a=4: 2*(v/a) + (L - v^2/a)/v = 0.5*2 + 0 = 1.0 s
  assert_true(prof.duration < 1.2)
  assert_true(prof.duration > 0.9)
  // Faster than conservative constant speed 0.5 m/s (2.0 s)
  assert_true(prof.duration < 2.0)
}

///|
test "toppra handles both positive and negative b coupling terms" {
  let n = 21
  let bounds : Array[@trajectory.PathBound] = Array::makei(n, fn(i) {
    let b = if i % 2 == 0 { 0.5 } else { -0.5 }
    { sd_max: 1.5, a: 1.0, b, low: -3.0, high: 3.0, }
  })
  let prof = @trajectory.toppra(bounds, sd_start=0.0, sd_end=0.0)
  assert_true(prof.duration > 0.0)
  for i in 0..<(n - 1) {
    let pt = prof.points[i]
    assert_true(pt.sd <= 1.5 + 1.0e-9)
    let lhs = bounds[i].a * pt.sdd + bounds[i].b * pt.sd * pt.sd
    assert_true(lhs >= bounds[i].low - 1.0e-6 && lhs <= bounds[i].high + 1.0e-6)
  }
}

///|
test "toppra refuses fewer than two knots" {
  let res : Result[@trajectory.ToppraProfile, @spec.Refused] = Ok(
    @trajectory.toppra([{ sd_max: 1.0, a: 1.0, b: 0.0, low: -1.0, high: 1.0, }]),
  ) catch {
    e => Err(e)
  }
  assert_true(res is Err(Dimension(_)))
}

///|
test "toppra PathBound::from_dynamics extracts torque-limited bounds" {
  let bounds = @trajectory.PathBound::from_dynamics(
    q=[0.0, 0.0],
    dq=[1.0, 0.5],
    ddq=[0.0, 0.0],
    tau_min=[-5.0, -5.0],
    tau_max=[5.0, 5.0],
    qd_max=[2.0, 2.0],
    rnea=fn(_q, _qd, qdd) { [2.0 * qdd[0] + 1.0, qdd[1] - 0.5] },
  )
  assert_eq(bounds.length(), 2)
  assert_true((bounds[0].a - 2.0).abs() < 1.0e-12)
  assert_true((bounds[0].low + 6.0).abs() < 1.0e-12)
  assert_true((bounds[0].high - 4.0).abs() < 1.0e-12)
  assert_true((bounds[0].sd_max - 2.0).abs() < 1.0e-12)
  assert_true((bounds[1].sd_max - 4.0).abs() < 1.0e-12)
}
