// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Safe-corridor B-spline optimization (via `@moonopt/qp` and
// `@moonpath/octree.SafeCorridor3D`) and piecewise minimum-jerk `MincoTrajectory`.

///|
/// A 3D piecewise minimum-jerk quintic polynomial trajectory connecting a
/// sequence of waypoints with prescribed segment durations.
#derive(Debug)
pub struct MincoTrajectory {
  /// Segment durations `T_0, ..., T_{M-1}`.
  durations : Array[Double]
  /// Per-segment coefficients for X, Y, Z (each length 6: c0..c5).
  coeffs_x : Array[FixedArray[Double]]
  coeffs_y : Array[FixedArray[Double]]
  coeffs_z : Array[FixedArray[Double]]
  /// Total trajectory duration.
  total : Double
}

///|
/// Fits a single 1D quintic polynomial segment matching `(p0, v0, a0)` at `0`
/// and `(p1, v1, a1)` at `T`.
fn fit_quintic_1d(
  p0 : Double,
  v0 : Double,
  a0 : Double,
  p1 : Double,
  v1 : Double,
  a1 : Double,
  t : Double,
) -> FixedArray[Double] {
  let c0 = p0
  let c1 = v0
  let c2 = 0.5 * a0
  let t2 = t * t
  let t3 = t2 * t
  let t4 = t3 * t
  let t5 = t4 * t
  let b0 = p1 - c0 - c1 * t - c2 * t2
  let b1 = v1 - c1 - 2.0 * c2 * t
  let b2 = a1 - 2.0 * c2
  // Closed-form inverse of the 3x3 boundary matrix for (c3, c4, c5)
  let c3 = (10.0 * b0 - 4.0 * b1 * t + 0.5 * b2 * t2) / t3
  let c4 = (-15.0 * b0 + 7.0 * b1 * t - b2 * t2) / t4
  let c5 = (6.0 * b0 - 3.0 * b1 * t + 0.5 * b2 * t2) / t5
  [c0, c1, c2, c3, c4, c5]
}

///|
/// Evaluates a 1D quintic polynomial `(pos, vel, acc, jerk)` at local time `t`.
fn eval_quintic_1d(
  c : FixedArray[Double],
  t : Double,
) -> (Double, Double, Double, Double) {
  let t2 = t * t
  let t3 = t2 * t
  let t4 = t3 * t
  let t5 = t4 * t
  let pos = c[0] + c[1] * t + c[2] * t2 + c[3] * t3 + c[4] * t4 + c[5] * t5
  let vel = c[1] +
    2.0 * c[2] * t +
    3.0 * c[3] * t2 +
    4.0 * c[4] * t3 +
    5.0 * c[5] * t4
  let acc = 2.0 * c[2] + 6.0 * c[3] * t + 12.0 * c[4] * t2 + 20.0 * c[5] * t3
  let jerk = 6.0 * c[3] + 24.0 * c[4] * t + 60.0 * c[5] * t2
  (pos, vel, acc, jerk)
}

///|
/// Computes finite-difference interior waypoint velocities preserving C1 smoothness.
fn waypoint_velocities(
  pts : Array[(Double, Double, Double)],
  durations : Array[Double],
  v_start : (Double, Double, Double),
  v_end : (Double, Double, Double),
) -> Array[(Double, Double, Double)] {
  let m = pts.length()
  let vels = Array::make(m, (0.0, 0.0, 0.0))
  vels[0] = v_start
  vels[m - 1] = v_end
  for i in 1..<(m - 1) {
    let dt = durations[i - 1] + durations[i]
    let inv = if dt > 1.0e-12 { 1.0 / dt } else { 0.0 }
    vels[i] = (
      (pts[i + 1].0 - pts[i - 1].0) * inv,
      (pts[i + 1].1 - pts[i - 1].1) * inv,
      (pts[i + 1].2 - pts[i - 1].2) * inv,
    )
  }
  vels
}

///|
/// Builds a `MincoTrajectory` through 3D `waypoints` with positive segment `durations`.
pub fn MincoTrajectory::new(
  waypoints : Array[(Double, Double, Double)],
  durations : Array[Double],
  v_start~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
  v_end~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
) -> MincoTrajectory raise @spec.Refused {
  let m = waypoints.length()
  if m < 2 || durations.length() != m - 1 {
    raise @spec.Refused::Dimension(got=durations.length(), want=m - 1)
  }
  let mut total = 0.0
  for d in durations {
    if d <= 0.0 {
      raise @spec.Refused::Gain(got=d)
    }
    total = total + d
  }
  let vels = waypoint_velocities(waypoints, durations, v_start, v_end)
  let coeffs_x : Array[FixedArray[Double]] = []
  let coeffs_y : Array[FixedArray[Double]] = []
  let coeffs_z : Array[FixedArray[Double]] = []
  for i in 0..<(m - 1) {
    let t = durations[i]
    coeffs_x.push(
      fit_quintic_1d(
        waypoints[i].0,
        vels[i].0,
        0.0,
        waypoints[i + 1].0,
        vels[i + 1].0,
        0.0,
        t,
      ),
    )
    coeffs_y.push(
      fit_quintic_1d(
        waypoints[i].1,
        vels[i].1,
        0.0,
        waypoints[i + 1].1,
        vels[i + 1].1,
        0.0,
        t,
      ),
    )
    coeffs_z.push(
      fit_quintic_1d(
        waypoints[i].2,
        vels[i].2,
        0.0,
        waypoints[i + 1].2,
        vels[i + 1].2,
        0.0,
        t,
      ),
    )
  }
  { durations, coeffs_x, coeffs_y, coeffs_z, total, }
}

///|
/// Total duration of the `MincoTrajectory`.
pub fn MincoTrajectory::duration(self : MincoTrajectory) -> Double {
  self.total
}

///|
/// Evaluates the 3D position `(x, y, z)` at time `t`.
pub fn MincoTrajectory::position(
  self : MincoTrajectory,
  t : Double,
) -> (Double, Double, Double) {
  let clamped = if t < 0.0 {
    0.0
  } else if t > self.total {
    self.total
  } else {
    t
  }
  let mut rem = clamped
  let mut idx = 0
  while idx + 1 < self.durations.length() && rem > self.durations[idx] {
    rem = rem - self.durations[idx]
    idx = idx + 1
  }
  let (px, _, _, _) = eval_quintic_1d(self.coeffs_x[idx], rem)
  let (py, _, _, _) = eval_quintic_1d(self.coeffs_y[idx], rem)
  let (pz, _, _, _) = eval_quintic_1d(self.coeffs_z[idx], rem)
  (px, py, pz)
}

///|
/// Optimises 3D waypoints strictly inside a `@moonpath/octree.SafeCorridor3D`
/// box sequence via `@moonopt/qp` (minimising second-difference smoothness
/// energy) and returns the resulting `MincoTrajectory`.
pub fn corridor_minco(
  corridor : @octree.SafeCorridor3D,
  start : (Double, Double, Double),
  goal : (Double, Double, Double),
  segment_time~ : Double = 1.0,
) -> MincoTrajectory raise @spec.Refused {
  let boxes = corridor.boxes()
  let n = boxes.length()
  if n == 0 {
    raise @spec.Refused::Empty
  }
  if segment_time <= 0.0 {
    raise @spec.Refused::Gain(got=segment_time)
  }
  // Optimize one interior waypoint per corridor box on each axis independently
  // using a tridiagonal smoothness QP subject to the box bounds.
  let solve_axis = fn(
    s : Double,
    g : Double,
    lo_fn : (@octree.Aabb3) -> Double,
    hi_fn : (@octree.Aabb3) -> Double,
  ) -> Array[Double] {
    let p = Array::makei(n, fn(_) { Array::make(n, 0.0) })
    let q = Array::make(n, 0.0)
    for i in 0..<n {
      p[i][i] = 4.0
      if i > 0 {
        p[i][i - 1] = -2.0
        p[i - 1][i] = -2.0
      }
    }
    q[0] = -2.0 * s
    q[n - 1] = q[n - 1] - 2.0 * g
    let a = Array::makei(n, fn(i) {
      Array::makei(n, fn(j) { if i == j { 1.0 } else { 0.0 } })
    })
    let lo = Array::makei(n, fn(i) { lo_fn(boxes[i]) })
    let hi = Array::makei(n, fn(i) { hi_fn(boxes[i]) })
    let res = @qp.solve_qp_prox(p, q, a, lo, hi, tol=1.0e-8, max_iter=400)
    Array::makei(n, fn(i) { res.x[i] })
  }
  let xs = solve_axis(start.0, goal.0, fn(b) { b.min.x.to_double() }, fn(b) {
    b.max.x.to_double()
  })
  let ys = solve_axis(start.1, goal.1, fn(b) { b.min.y.to_double() }, fn(b) {
    b.max.y.to_double()
  })
  let zs = solve_axis(start.2, goal.2, fn(b) { b.min.z.to_double() }, fn(b) {
    b.max.z.to_double()
  })
  let wps : Array[(Double, Double, Double)] = [start]
  for i in 0..<n {
    wps.push((xs[i], ys[i], zs[i]))
  }
  wps.push(goal)
  let durations = Array::make(wps.length() - 1, segment_time)
  MincoTrajectory::new(wps, durations)
}
