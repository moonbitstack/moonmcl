// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Acceleration transition and peak-velocity search for the jerk-limited S-curve.

///|
/// One piece of the acceleration profile: a jerk held for a time.
type Leg = (Double, Double)

///|
/// Advance a state by `dt` seconds at a constant `jerk`.
fn advance(
  state : (Double, Double, Double),
  jerk : Double,
  dt : Double,
) -> (Double, Double, Double) {
  let (position, velocity, acceleration) = state
  (
    position +
    velocity * dt +
    0.5 * acceleration * dt * dt +
    jerk * dt * dt * dt / 6.0,
    velocity + acceleration * dt + 0.5 * jerk * dt * dt,
    acceleration + jerk * dt,
  )
}

///|
/// The state after a run of legs, starting from rest at the origin.
fn run(
  legs : Array[Leg],
  velocity : Double,
  acceleration : Double,
) -> (Double, Double, Double, Double) {
  let mut position = 0.0
  let mut v = velocity
  let mut a = acceleration
  let mut t = 0.0
  for leg in legs {
    let (jerk, time) = leg
    let (p, nv, na) = advance((position, v, a), jerk, time)
    position = p
    v = nv
    a = na
    t = t + time
  }
  (v, a, position, t)
}

///|
/// The fastest jerk-limited change of the acceleration from `a_in` to `a_out`
/// that adds `dv` to the velocity, or `None` when the limits do not allow it.
fn transition(
  a_in : Double,
  a_out : Double,
  dv : Double,
  a_max : Double,
  j_max : Double,
) -> Array[Leg]? {
  if dv.abs() < 1.0e-12 && (a_in - a_out).abs() < 1.0e-12 {
    return Some([])
  }
  let upper_start = if a_in > a_out { a_in } else { a_out }
  let lower_start = if a_in < a_out { a_in } else { a_out }
  let sums = a_in * a_in + a_out * a_out
  let upper_area = fn(e : Double) -> Double {
    (2.0 * e * e - sums) / (2.0 * j_max)
  }
  let upper_time = fn(e : Double) -> Double {
    (e - a_in) / j_max + (e - a_out) / j_max
  }
  let lower_area = fn(e : Double) -> Double {
    (sums - 2.0 * e * e) / (2.0 * j_max)
  }
  let lower_time = fn(e : Double) -> Double {
    (a_in - e) / j_max + (a_out - e) / j_max
  }
  let times : Array[Double] = []
  let ups : Array[Double] = []
  let peaks : Array[Double] = []
  let holds : Array[Double] = []
  let top_area = upper_area(a_max)
  if dv > top_area + 1.0e-12 {
    let hold = (dv - top_area) / a_max
    times.push(upper_time(a_max) + hold)
    ups.push(1.0)
    peaks.push(a_max)
    holds.push(hold)
  } else if dv >= upper_area(upper_start) - 1.0e-12 {
    let inner = 2.0 * j_max * dv + sums
    let e = ((if inner > 0.0 { inner } else { 0.0 }) / 2.0).sqrt()
    times.push(upper_time(e))
    ups.push(1.0)
    peaks.push(e)
    holds.push(0.0)
  }
  let bottom_area = lower_area(-a_max)
  if dv < bottom_area - 1.0e-12 {
    let hold = (bottom_area - dv) / a_max
    times.push(lower_time(-a_max) + hold)
    ups.push(-1.0)
    peaks.push(-a_max)
    holds.push(hold)
  } else if dv <= lower_area(lower_start) + 1.0e-12 {
    let inner = sums - 2.0 * j_max * dv
    let e = -((if inner > 0.0 { inner } else { 0.0 }) / 2.0).sqrt()
    times.push(lower_time(e))
    ups.push(-1.0)
    peaks.push(e)
    holds.push(0.0)
  }
  if times.length() == 0 {
    return None
  }
  let mut choice = 0
  for i in 1..<times.length() {
    if times[i] < times[choice] {
      choice = i
    }
  }
  let up = ups[choice]
  let e = peaks[choice]
  let hold = holds[choice]
  if up > 0.0 {
    Some([
      (j_max, ((e - a_in) / j_max).max(0.0)),
      (0.0, hold.max(0.0)),
      (-j_max, ((e - a_out) / j_max).max(0.0)),
    ])
  } else {
    Some([
      (-j_max, ((a_in - e) / j_max).max(0.0)),
      (0.0, hold.max(0.0)),
      (j_max, ((a_out - e) / j_max).max(0.0)),
    ])
  }
}

///|
/// The profile that cruises at `peak`: ramps up to it, holds it, ramps down.
fn profile_at(
  peak : Double,
  distance : Double,
  start_velocity : Double,
  start_acceleration : Double,
  end_velocity : Double,
  end_acceleration : Double,
  a_max : Double,
  j_max : Double,
) -> Array[Leg]? {
  let up = transition(
    start_acceleration,
    0.0,
    peak - start_velocity,
    a_max,
    j_max,
  )
  let down = transition(
    0.0,
    end_acceleration,
    end_velocity - peak,
    a_max,
    j_max,
  )
  match (up, down) {
    (Some(first), Some(second)) => {
      let (_, _, up_distance, _) = run(
        first, start_velocity, start_acceleration,
      )
      let (_, _, down_distance, _) = run(second, peak, 0.0)
      if up_distance + down_distance > distance + 1.0e-12 {
        return None
      }
      let cruise = if peak < 1.0e-12 {
        0.0
      } else {
        let room = (distance - up_distance - down_distance) / peak
        if room < -1.0e-9 {
          return None
        }
        room.max(0.0)
      }
      let legs : Array[Leg] = []
      for leg in first {
        legs.push(leg)
      }
      legs.push((0.0, cruise))
      for leg in second {
        legs.push(leg)
      }
      let (v, a, p, _) = run(legs, start_velocity, start_acceleration)
      if (v - end_velocity).abs() > 1.0e-7 ||
        (a - end_acceleration).abs() > 1.0e-7 ||
        (p - distance).abs() > 1.0e-7 {
        return None
      }
      Some(legs)
    }
    _ => None
  }
}

///|
/// The time of a leg list, or infinity when no profile exists.
fn profile_time(legs : Array[Leg]?) -> Double {
  match legs {
    None => 1.0e30
    Some(list) => {
      let mut total = 0.0
      for leg in list {
        total = total + leg.1
      }
      total
    }
  }
}

///|
/// Searches for the time-optimal cruising peak velocity over `[0, span]`.
fn solve_legs(
  distance : Double,
  start_velocity : Double,
  start_acceleration : Double,
  end_velocity : Double,
  end_acceleration : Double,
  v_max : Double,
  a_max : Double,
  j_max : Double,
) -> Array[Leg]? {
  let build = fn(peak : Double) -> Array[Leg]? {
    profile_at(
      peak, distance, start_velocity, start_acceleration, end_velocity, end_acceleration,
      a_max, j_max,
    )
  }
  let span = if v_max > start_velocity { v_max } else { start_velocity }
  let span = if end_velocity > span { end_velocity } else { span }
  let steps = 96
  let mut best : Array[Leg]? = None
  let mut best_time = 1.0e30
  let mut best_step = 0
  for i in 0..<=steps {
    let peak = span * i.to_double() / steps.to_double()
    let legs = build(peak)
    let time = profile_time(legs)
    if time < best_time {
      best_time = time
      best = legs
      best_step = i
    }
  }
  match best {
    None => None
    Some(_) => {
      let mut low = span *
        (if best_step > 0 { best_step - 1 } else { 0 }).to_double() /
        steps.to_double()
      let mut high = span *
        (if best_step < steps { best_step + 1 } else { steps }).to_double() /
        steps.to_double()
      for _ in 0..<80 {
        let third = (high - low) / 3.0
        let left = build(low + third)
        let right = build(high - third)
        if profile_time(left) <= profile_time(right) {
          high = high - third
          if profile_time(left) < best_time {
            best_time = profile_time(left)
            best = left
          }
        } else {
          low = low + third
          if profile_time(right) < best_time {
            best_time = profile_time(right)
            best = right
          }
        }
      }
      best
    }
  }
}
