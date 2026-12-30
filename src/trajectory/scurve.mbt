// The jerk-limited 7-segment S-curve trajectory profile.

///|
/// A jerk-limited S-curve.
pub(all) struct Scurve {
  distance : Double
  sign : Double
  duration : Double
  phases : Array[Double]
  jerks : Array[Double]
  starts : Array[(Double, Double, Double)]
}

///|
/// An S-curve over `distance` with the given limits and boundary conditions.
pub fn scurve(
  distance~ : Double,
  v_max~ : Double,
  a_max~ : Double,
  j_max~ : Double,
  start_velocity~ : Double = 0.0,
  start_acceleration~ : Double = 0.0,
  end_velocity~ : Double = 0.0,
  end_acceleration~ : Double = 0.0,
) -> Scurve raise @spec.Refused {
  if v_max <= 0.0 {
    raise @spec.Refused::Gain(got=v_max)
  }
  if a_max <= 0.0 {
    raise @spec.Refused::Gain(got=a_max)
  }
  if j_max <= 0.0 {
    raise @spec.Refused::Gain(got=j_max)
  }
  if start_acceleration.abs() > a_max || end_acceleration.abs() > a_max {
    raise @spec.Refused::Unreachable
  }
  let sign = if distance < 0.0 { -1.0 } else { 1.0 }
  let span = (distance * sign).abs()
  let first_velocity = start_velocity * sign
  let last_velocity = end_velocity * sign
  let first_acceleration = start_acceleration * sign
  let last_acceleration = end_acceleration * sign
  if first_velocity < 0.0 || last_velocity < 0.0 {
    raise @spec.Refused::Unreachable
  }
  if first_velocity > v_max || last_velocity > v_max {
    raise @spec.Refused::Unreachable
  }
  let legs = match
    solve_legs(
      span, first_velocity, first_acceleration, last_velocity, last_acceleration,
      v_max, a_max, j_max,
    ) {
    None => raise @spec.Refused::Unreachable
    Some(found) => found
  }
  let phases : Array[Double] = []
  let jerks : Array[Double] = []
  for leg in legs {
    if leg.1 > 1.0e-12 {
      phases.push(leg.1)
      jerks.push(leg.0)
    }
  }
  if phases.length() == 0 {
    phases.push(0.0)
    jerks.push(0.0)
  }
  let starts = Array::make(phases.length() + 1, (0.0, 0.0, 0.0))
  starts[0] = (0.0, first_velocity, first_acceleration)
  for i in 0..<phases.length() {
    starts[i + 1] = advance(starts[i], jerks[i], phases[i])
  }
  let mut duration = 0.0
  for i in 0..<phases.length() {
    duration = duration + phases[i]
  }
  { distance, sign, duration, phases, jerks, starts, }
}

///|
pub impl @spec.Trajectory for Scurve with fn duration(self) {
  self.duration
}

///|
pub impl @spec.Trajectory for Scurve with fn sample(self, t) {
  let clamped = if t < 0.0 {
    0.0
  } else if t > self.duration {
    self.duration
  } else {
    t
  }
  let mut remaining = clamped
  let mut index = 0
  while index < self.phases.length() && remaining > self.phases[index] {
    remaining = remaining - self.phases[index]
    index = index + 1
  }
  let (position, velocity, acceleration, jerk) = if index >=
    self.phases.length() {
    let last = self.starts[self.phases.length()]
    (last.0, last.1, last.2, 0.0)
  } else {
    let state = advance(self.starts[index], self.jerks[index], remaining)
    (state.0, state.1, state.2, self.jerks[index])
  }
  @spec.Sample::new(
    position=position * self.sign,
    velocity=velocity * self.sign,
    acceleration=acceleration * self.sign,
    jerk=jerk * self.sign,
  )
}

///|
pub extend Scurve with @spec.Trajectory::{duration, sample}
