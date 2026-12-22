// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Frequency-domain response, stability margins, Lyapunov Gramians, and
// gain-scheduled controller tests.

///|
test "bode and nyquist match analytical first-order transfer function G(s) = 1 / (s + 1)" {
  let omegas = [0.0, 1.0, 10.0]
  let pts = @control.bode([1.0], [1.0, 1.0], omegas)
  let nyq = @control.nyquist([1.0], [1.0, 1.0], omegas)
  assert_eq(pts.length(), 3)
  assert_true((pts[0].magnitude - 1.0).abs() < 1.0e-12)
  assert_true(pts[0].phase_rad.abs() < 1.0e-12)
  // At w = 1: G(j) = 0.5 - 0.5j, |G| = 1/sqrt(2), phase = -pi/4
  assert_true((pts[1].magnitude - 1.0 / 2.0.sqrt()).abs() < 1.0e-12)
  assert_true((pts[1].phase_rad + 0.7853981633974483).abs() < 1.0e-12)
  assert_true((nyq[1].0 - 0.5).abs() < 1.0e-12)
  assert_true((nyq[1].1 + 0.5).abs() < 1.0e-12)
}

///|
test "margin matches analytical formula for second-order plant G(s) = 1 / (s^2 + 2*zeta*s)" {
  // For G(s) = wn^2 / (s*(s + 2*zeta*wn)) with wn = 1, zeta = 0.5:
  // Gain crossover wc = sqrt(sqrt(1 + 4*zeta^4) - 2*zeta^2)
  // Phase margin PM = atan(2*zeta / wc)
  let zeta = 0.5
  let wc = ((1.0 + 4.0 * zeta * zeta * zeta * zeta).sqrt() - 2.0 * zeta * zeta).sqrt()
  let pm_exact = @math.atan2(2.0 * zeta, wc)
  let omegas : Array[Double] = []
  for i in 0..<2000 {
    let exp = -1.0 + 2.0 * i.to_double() / 1999.0
    omegas.push(@math.pow(10.0, exp))
  }
  let m = @control.margin([1.0], [1.0, 2.0 * zeta, 0.0], omegas)
  assert_true((m.wp_rad - wc).abs() < 1.0e-3)
  assert_true((m.phase_margin_rad - pm_exact).abs() < 1.0e-3)
  // Second-order system has infinite gain margin
  assert_true(m.gain_margin > 1.0e10)
}

///|
test "margin finds exact gain crossover and gain margin for third-order plant G(s) = 1 / (s + 1)^3" {
  // Phase hits -pi at w = sqrt(3), where G(j sqrt(3)) = -1/8 => GM = 8
  let omegas : Array[Double] = []
  for i in 0..<3000 {
    let exp = -0.5 + 1.5 * i.to_double() / 2999.0
    omegas.push(@math.pow(10.0, exp))
  }
  let m = @control.margin([1.0], [1.0, 3.0, 3.0, 1.0], omegas)
  assert_true((m.wg_rad - 3.0.sqrt()).abs() < 1.0e-2)
  assert_true((m.gain_margin - 8.0).abs() < 5.0e-2)
}

///|
test "continuous and discrete Lyapunov Gramians satisfy their defining equations" {
  let a = @spec.mof([[-1.0, 0.0], [1.0, -2.0]])
  let b = @spec.mof([[1.0], [0.0]])
  let c = @spec.mof([[0.0, 1.0]])
  let wc = @control.controllability_gramian(a, b, discrete=false)
  let wo = @control.observability_gramian(a, c, discrete=false)
  let res_c = @spec.madd(
    @spec.madd(@spec.mmul(a, wc), @spec.mmul(wc, @spec.mtrans(a))),
    @spec.mmul(b, @spec.mtrans(b)),
  )
  let res_o = @spec.madd(
    @spec.madd(@spec.mmul(@spec.mtrans(a), wo), @spec.mmul(wo, a)),
    @spec.mmul(@spec.mtrans(c), c),
  )
  assert_true(@spec.mapprox(res_c, @spec.mzeros(2, 2), tolerance=1.0e-9))
  assert_true(@spec.mapprox(res_o, @spec.mzeros(2, 2), tolerance=1.0e-9))

  // Discrete stable plant
  let ad = @spec.mof([[0.5, 0.1], [0.0, 0.6]])
  let wd = @control.controllability_gramian(ad, b, discrete=true)
  let res_d = @spec.madd(
    @spec.msub(@spec.mmul(@spec.mmul(ad, wd), @spec.mtrans(ad)), wd),
    @spec.mmul(b, @spec.mtrans(b)),
  )
  assert_true(@spec.mapprox(res_d, @spec.mzeros(2, 2), tolerance=1.0e-9))
}

///|
test "GainScheduled interpolates linearly and implements Controller" {
  let k0 = @spec.mof([[1.0, 2.0]])
  let k1 = @spec.mof([[3.0, 6.0]])
  let gs = @control.GainScheduled::new([0.0, 10.0], [k0, k1])
  gs.set_point(5.0)
  let km = gs.gain()
  assert_true((@spec.mget(km, 0, 0) - 2.0).abs() < 1.0e-12)
  assert_true((@spec.mget(km, 0, 1) - 4.0).abs() < 1.0e-12)
  let ctrl : &@spec.Controller = gs
  let u = ctrl.update(@spec.vof([0.0, 0.0]), @spec.vof([1.0, 0.5]), 0.1)
  assert_true((@spec.vget(u, 0) + 4.0).abs() < 1.0e-12)
  ctrl.reset()
  assert_true((@spec.mget(gs.gain(), 0, 0) - 1.0).abs() < 1.0e-12)
}
