// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// TOPP-RA (Time-Optimal Path Parameterization based on Reachability Analysis):
// backward-forward reachability sweep over path parameter `s in [0, 1]` under
// velocity and second-order acceleration/torque inequalities.

///|
/// Discrete path constraint `a_i * s_ddot + b_i * s_dot^2 in [low, high]` and
/// maximum path velocity `s_dot <= sd_max` at grid knot `i`.
#derive(Debug)
pub(all) struct PathBound {
  sd_max : Double
  a : Double
  b : Double
  low : Double
  high : Double
}

///|
/// Time-scaled path sample produced by `toppra`.
#derive(Debug)
pub(all) struct ToppraPoint {
  s : Double
  t : Double
  sd : Double
  sdd : Double
}

///|
/// Result of time-optimal path parameterization along `s in [0, 1]`.
#derive(Debug)
pub(all) struct ToppraProfile {
  duration : Double
  points : Array[ToppraPoint]
}

///|
/// Computes the feasible interval `[x_min, x_max]` of `x = s_dot^2` at knot `i`
/// given reachable `x_next` and grid step `ds` (with `x_next = x + 2 ds * sdd`).
fn feasible_x_bounds(
  b : PathBound,
  ds : Double,
  x_lo_next : Double,
  x_hi_next : Double,
) -> (Double, Double) {
  let mut lo = 0.0
  let mut hi = b.sd_max * b.sd_max
  if b.a.abs() < 1.0e-12 {
    if b.b.abs() >= 1.0e-12 {
      let v1 = b.low / b.b
      let v2 = b.high / b.b
      let bl = if v1 < v2 { v1 } else { v2 }
      let bh = if v1 > v2 { v1 } else { v2 }
      if bl > lo {
        lo = bl
      }
      if bh < hi {
        hi = bh
      }
    }
    return (lo, if hi < lo { lo } else { hi })
  }
  // sdd = (x_next - x) / (2 ds)
  // => c1 * x_next + c2 * x in [low, high], where c1 = a / (2 ds), c2 = b - c1
  let c1 = b.a / (2.0 * ds)
  let c2 = b.b - c1
  let p1 = c1 * x_lo_next
  let p2 = c1 * x_hi_next
  let m_lo = if p1 < p2 { p1 } else { p2 }
  let m_hi = if p1 > p2 { p1 } else { p2 }
  let rhs_lo = b.low - m_hi
  let rhs_hi = b.high - m_lo
  if c2 > 1.0e-12 {
    let r_lo = rhs_lo / c2
    let r_hi = rhs_hi / c2
    if r_lo > lo {
      lo = r_lo
    }
    if r_hi < hi {
      hi = r_hi
    }
  } else if c2 < -1.0e-12 {
    let r_lo = rhs_hi / c2
    let r_hi = rhs_lo / c2
    if r_lo > lo {
      lo = r_lo
    }
    if r_hi < hi {
      hi = r_hi
    }
  }
  if hi < lo {
    (lo, lo)
  } else {
    (lo, hi)
  }
}

///|
/// Solves discrete TOPP-RA time-optimal path parameterization across `knots`
/// evenly spaced path samples in `[0, 1]` with boundary speeds `sd_start`, `sd_end`.
pub fn toppra(
  bounds : Array[PathBound],
  sd_start~ : Double = 0.0,
  sd_end~ : Double = 0.0,
) -> ToppraProfile raise @spec.Refused {
  let n = bounds.length()
  if n < 2 {
    raise @spec.Refused::Dimension(got=n, want=2)
  }
  let ds = 1.0 / (n - 1).to_double()
  let k_lo = Array::make(n, 0.0)
  let k_hi = Array::make(n, 0.0)
  k_lo[n - 1] = sd_end * sd_end
  k_hi[n - 1] = sd_end * sd_end
  // Backward reachability pass
  let mut i = n - 2
  while i >= 0 {
    let (lo, hi) = feasible_x_bounds(bounds[i], ds, k_lo[i + 1], k_hi[i + 1])
    k_lo[i] = lo
    k_hi[i] = hi
    i = i - 1
  }
  // Forward greedy time-optimal pass
  let x = Array::make(n, 0.0)
  let sdd = Array::make(n, 0.0)
  let start_x = sd_start * sd_start
  x[0] = if start_x < k_lo[0] {
    k_lo[0]
  } else if start_x > k_hi[0] {
    k_hi[0]
  } else {
    start_x
  }
  for k in 0..<(n - 1) {
    let b = bounds[k]
    let mut u_max = if b.a > 1.0e-12 {
      (b.high - b.b * x[k]) / b.a
    } else if b.a < -1.0e-12 {
      (b.low - b.b * x[k]) / b.a
    } else {
      0.0
    }
    let u_min = if b.a > 1.0e-12 {
      (b.low - b.b * x[k]) / b.a
    } else if b.a < -1.0e-12 {
      (b.high - b.b * x[k]) / b.a
    } else {
      0.0
    }
    if u_max < u_min {
      u_max = u_min
    }
    let mut x_next = x[k] + 2.0 * ds * u_max
    if x_next > k_hi[k + 1] {
      x_next = k_hi[k + 1]
    }
    if x_next < k_lo[k + 1] {
      x_next = k_lo[k + 1]
    }
    let acc = (x_next - x[k]) / (2.0 * ds)
    sdd[k] = acc
    x[k + 1] = if x_next > 0.0 { x_next } else { 0.0 }
  }
  sdd[n - 1] = 0.0
  let points : Array[ToppraPoint] = []
  let mut t = 0.0
  for k in 0..<n {
    let sd = x[k].sqrt()
    points.push({ s: k.to_double() * ds, t, sd, sdd: sdd[k], })
    if k + 1 < n {
      let sd_next = x[k + 1].sqrt()
      let avg = 0.5 * (sd + sd_next)
      let dt = if avg > 1.0e-9 { ds / avg } else { ds / 1.0e-3 }
      t = t + dt
    }
  }
  { duration: t, points, }
}
