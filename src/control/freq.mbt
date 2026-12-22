// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Frequency-domain response (Bode, Nyquist), stability margins, Lyapunov
// Gramians via `@moonvec/linalg.solve_lyapunov`, and gain-scheduled control.

///|
/// Single frequency sample of a SISO frequency response `G(j omega)`.
#derive(Debug)
pub(all) struct FreqPoint {
  omega : Double
  re : Double
  im : Double
  magnitude : Double
  phase_rad : Double
}

///|
/// Gain and phase stability margins for an open-loop frequency sweep.
#derive(Debug)
pub(all) struct Margin {
  gain_margin : Double
  phase_margin_rad : Double
  wg_rad : Double
  wp_rad : Double
}

///|
/// Evaluates a rational SISO transfer function `num(s) / den(s)` (descending
/// powers of `s`) at `s = j * omega`.
fn eval_tf_jw(
  num : Array[Double],
  den : Array[Double],
  omega : Double,
) -> (Double, Double) {
  let eval_poly = fn(coeffs : Array[Double]) -> (Double, Double) {
    let mut re = 0.0
    let mut im = 0.0
    for c in coeffs {
      let nr = -im * omega + c
      let ni = re * omega
      re = nr
      im = ni
    }
    (re, im)
  }
  let (nr, ni) = eval_poly(num)
  let (dr, di) = eval_poly(den)
  let d2 = dr * dr + di * di
  if d2 <= 1.0e-30 {
    (0.0, 0.0)
  } else {
    ((nr * dr + ni * di) / d2, (ni * dr - nr * di) / d2)
  }
}

///|
/// Computes Bode frequency response samples over `omegas` (rad/s) for a SISO
/// continuous-time transfer function `num(s) / den(s)` (descending powers).
pub fn bode(
  num : Array[Double],
  den : Array[Double],
  omegas : Array[Double],
) -> Array[FreqPoint] {
  let out : Array[FreqPoint] = []
  for w in omegas {
    let (re, im) = eval_tf_jw(num, den, w)
    out.push({
      omega: w,
      re,
      im,
      magnitude: (re * re + im * im).sqrt(),
      phase_rad: @math.atan2(im, re),
    })
  }
  out
}

///|
/// Returns Nyquist `(re, im)` frequency-response pairs over `omegas` (rad/s).
pub fn nyquist(
  num : Array[Double],
  den : Array[Double],
  omegas : Array[Double],
) -> Array[(Double, Double)] {
  bode(num, den, omegas).map(fn(p) { (p.re, p.im) })
}

///|
/// Estimates gain and phase stability margins from a monotonically increasing
/// logarithmic sweep `omegas` (rad/s) for `num(s) / den(s)`.
pub fn margin(
  num : Array[Double],
  den : Array[Double],
  omegas : Array[Double],
) -> Margin {
  let pts = bode(num, den, omegas)
  let pi = 3.141592653589793
  let mut best_pm = 1.0e30
  let mut wp = 0.0
  let mut gm = 1.0e30
  let mut wg = 0.0
  for i in 1..<pts.length() {
    let p0 = pts[i - 1]
    let p1 = pts[i]
    // Gain crossover: |G(jw)| crosses 1.0
    if (p0.magnitude - 1.0) * (p1.magnitude - 1.0) <= 0.0 {
      let t = if (p1.magnitude - p0.magnitude).abs() > 1.0e-12 {
        (1.0 - p0.magnitude) / (p1.magnitude - p0.magnitude)
      } else {
        0.5
      }
      let w = p0.omega + t * (p1.omega - p0.omega)
      let (re, im) = eval_tf_jw(num, den, w)
      let ph = @math.atan2(im, re)
      let mut pm = pi + ph
      while pm > pi {
        pm = pm - 2.0 * pi
      }
      while pm < -pi {
        pm = pm + 2.0 * pi
      }
      if pm.abs() < best_pm.abs() {
        best_pm = pm
        wp = w
      }
    }
    // Phase crossover: imaginary part crosses 0 with real part < 0
    if p0.im * p1.im <= 0.0 && p0.re < 0.0 && p1.re < 0.0 {
      let t = if (p1.im - p0.im).abs() > 1.0e-12 {
        -p0.im / (p1.im - p0.im)
      } else {
        0.5
      }
      let w = p0.omega + t * (p1.omega - p0.omega)
      let (re, _) = eval_tf_jw(num, den, w)
      if re < -1.0e-12 {
        let cur_gm = -1.0 / re
        if cur_gm < gm {
          gm = cur_gm
          wg = w
        }
      }
    }
  }
  {
    gain_margin: gm,
    phase_margin_rad: if best_pm > 1.0e20 {
      pi
    } else {
      best_pm
    },
    wg_rad: wg,
    wp_rad: wp,
  }
}

///|
/// Computes the continuous or discrete controllability Gramian via
/// `@moonvec/linalg.solve_lyapunov` (`A W_c + W_c A^T = -B B^T` continuous;
/// `A W_c A^T - W_c + B B^T = 0` discrete).
pub fn controllability_gramian(
  a : @vec.NDArray,
  b : @vec.NDArray,
  discrete~ : Bool = false,
) -> @vec.NDArray raise @spec.Refused {
  let bbt = @spec.mmul(b, @spec.mtrans(b))
  let q = if discrete { bbt } else { @spec.mnegate(bbt) }
  @spec.msolve_lyapunov(a, q, discrete~)
}

///|
/// Computes the continuous or discrete observability Gramian via
/// `@moonvec/linalg.solve_lyapunov`.
pub fn observability_gramian(
  a : @vec.NDArray,
  c : @vec.NDArray,
  discrete~ : Bool = false,
) -> @vec.NDArray raise @spec.Refused {
  let ctc = @spec.mmul(@spec.mtrans(c), c)
  let q = if discrete { ctc } else { @spec.mnegate(ctc) }
  @spec.msolve_lyapunov(@spec.mtrans(a), q, discrete~)
}

///|
/// Gain-scheduled linear state-feedback controller linearly interpolating gain
/// matrices `K(sigma)` over sorted operating points `schedule`.
pub struct GainScheduled {
  schedule : Array[Double]
  gains : Array[@vec.NDArray]
  mut operating_point : Double
}

///|
/// Constructs a gain-scheduled controller from sorted `schedule` points and
/// matching feedback gain matrices `gains`.
pub fn GainScheduled::new(
  schedule : Array[Double],
  gains : Array[@vec.NDArray],
) -> GainScheduled raise @spec.Refused {
  if schedule.length() == 0 || schedule.length() != gains.length() {
    raise @spec.Refused::Dimension(got=gains.length(), want=schedule.length())
  }
  { schedule, gains, operating_point: schedule[0], }
}

///|
/// Updates the active scheduling variable `sigma`.
pub fn GainScheduled::set_point(self : GainScheduled, sigma : Double) -> Unit {
  self.operating_point = sigma
}

///|
/// Returns the interpolated gain matrix at the current scheduling variable.
pub fn GainScheduled::gain(self : GainScheduled) -> @vec.NDArray {
  let n = self.schedule.length()
  let s = self.operating_point
  if n == 1 || s <= self.schedule[0] {
    return self.gains[0]
  }
  if s >= self.schedule[n - 1] {
    return self.gains[n - 1]
  }
  for i in 1..<n {
    if s <= self.schedule[i] {
      let s0 = self.schedule[i - 1]
      let s1 = self.schedule[i]
      let t = (s - s0) / (s1 - s0)
      return @spec.madd(
        @spec.mscale(self.gains[i - 1], 1.0 - t),
        @spec.mscale(self.gains[i], t),
      )
    }
  }
  self.gains[n - 1]
}

///|
pub impl @spec.Controller for GainScheduled with fn update(
  self,
  reference,
  measurement,
  dt,
) {
  ignore(dt)
  let err = @spec.vsub(measurement, reference)
  @spec.vscale(@spec.mapply(self.gain(), err), -1.0)
}

///|
pub impl @spec.Controller for GainScheduled with fn reset(self) {
  self.operating_point = self.schedule[0]
}

///|
pub extend GainScheduled with @spec.Controller::{update, reset}
