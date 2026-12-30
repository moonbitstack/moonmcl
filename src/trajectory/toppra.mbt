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

///|
/// Extracts aggregate second-order path bounds `a * s_ddot + b * s_dot^2 in [low, high]`
/// across all joints at a single knot from geometric path derivatives `(dq, ddq)`,
/// torque limits `(tau_min, tau_max)`, joint velocity limits `qd_max`, and an
/// inverse-dynamics callback `rnea(q, qd, qdd) -> tau` (such as
/// `FeatherstoneModel::rnea`).
pub fn PathBound::from_dynamics(
  q~ : Array[Double],
  dq~ : Array[Double],
  ddq~ : Array[Double],
  tau_min~ : Array[Double],
  tau_max~ : Array[Double],
  qd_max~ : Array[Double],
  rnea~ : (Array[Double], Array[Double], Array[Double]) -> Array[Double],
) -> Array[PathBound] raise @spec.Refused {
  let n = q.length()
  if n == 0 ||
    dq.length() != n ||
    ddq.length() != n ||
    tau_min.length() != n ||
    tau_max.length() != n ||
    qd_max.length() != n {
    raise @spec.Refused::Dimension(got=dq.length(), want=n)
  }
  let zeros = Array::make(n, 0.0)
  let c = rnea(q, zeros, zeros)
  let m_dq = rnea(q, zeros, dq)
  let cor_ddq = rnea(q, dq, ddq)
  let bounds : Array[PathBound] = []
  for j in 0..<n {
    let a = m_dq[j] - c[j]
    let b = cor_ddq[j] - c[j]
    let low = tau_min[j] - c[j]
    let high = tau_max[j] - c[j]
    let sd_lim = if dq[j].abs() > 1.0e-12 {
      qd_max[j].abs() / dq[j].abs()
    } else {
      1.0e6
    }
    bounds.push({ sd_max: sd_lim, a, b, low, high, })
  }
  bounds
}

///|
/// Wraps a solved `ToppraProfile` as a continuous `@spec.Trajectory`.
pub struct ToppraTrajectory {
  profile : ToppraProfile
}

///|
/// Creates a `ToppraTrajectory` from a discrete `ToppraProfile`.
pub fn ToppraTrajectory::new(profile : ToppraProfile) -> ToppraTrajectory {
  { profile, }
}

///|
pub impl @spec.Trajectory for ToppraTrajectory with fn duration(self) {
  self.profile.duration
}

///|
pub impl @spec.Trajectory for ToppraTrajectory with fn sample(self, t) {
  let pts = self.profile.points
  let n = pts.length()
  if n == 0 {
    return @spec.Sample::new(
      position=0.0,
      velocity=0.0,
      acceleration=0.0,
      jerk=0.0,
    )
  }
  if t <= 0.0 {
    let p = pts[0]
    return @spec.Sample::new(
      position=p.s,
      velocity=p.sd,
      acceleration=p.sdd,
      jerk=0.0,
    )
  }
  if t >= self.profile.duration {
    let p = pts[n - 1]
    return @spec.Sample::new(
      position=p.s,
      velocity=p.sd,
      acceleration=p.sdd,
      jerk=0.0,
    )
  }
  let mut idx = 0
  while idx + 1 < n && pts[idx + 1].t < t {
    idx = idx + 1
  }
  let p0 = pts[idx]
  let p1 = pts[idx + 1]
  let dt = p1.t - p0.t
  let alpha = if dt > 1.0e-12 { (t - p0.t) / dt } else { 0.0 }
  let s = p0.s + alpha * (p1.s - p0.s)
  let sd = p0.sd + alpha * (p1.sd - p0.sd)
  let sdd = p0.sdd + alpha * (p1.sdd - p0.sdd)
  let jerk = if dt > 1.0e-12 { (p1.sdd - p0.sdd) / dt } else { 0.0 }
  @spec.Sample::new(position=s, velocity=sd, acceleration=sdd, jerk~)
}

///|
pub extend ToppraTrajectory with @spec.Trajectory::{duration, sample}
