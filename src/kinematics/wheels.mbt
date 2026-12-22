// The steering bases and the wheels that can push sideways. Each one answers the
// same two questions: what the body does for a set of wheel commands, and what
// commands produce a body motion.

///|
/// A bicycle model: the joint space is `(speed, steering angle)` and the task
/// space the body twist `(vx, vy, omega)`.
#derive(Debug)
pub(all) struct Bicycle {
  wheelbase : Double
}

///|
/// A bicycle with the given wheelbase.
pub fn Bicycle::new(wheelbase~ : Double) -> Bicycle raise @spec.Refused {
  if wheelbase <= 0.0 {
    raise @spec.Refused::Gain(got=wheelbase)
  }
  { wheelbase, }
}

///|
pub impl @spec.Kinematics for Bicycle with fn forward(self, q) {
  let velocity = @spec.vget(q, 0)
  let steering = @spec.vget(q, 1)
  @spec.vof([velocity, 0.0, velocity * @math.tan(steering) / self.wheelbase])
}

///|
pub impl @spec.Kinematics for Bicycle with fn inverse(self, x, seed?) {
  ignore(seed)
  let velocity = @spec.vget(x, 0)
  let rotation = @spec.vget(x, 2)
  let steering = if velocity.abs() < 1.0e-12 {
    0.0
  } else {
    @math.atan(rotation * self.wheelbase / velocity)
  }
  @spec.vof([velocity, steering])
}

///|
pub extend Bicycle with @spec.Kinematics::{forward, inverse, jacobian}

///|
/// The curvature a steering angle gives.
pub fn Bicycle::curvature(self : Bicycle, steering~ : Double) -> Double {
  @math.tan(steering) / self.wheelbase
}

///|
/// The steering angle a curvature needs.
pub fn Bicycle::steering(self : Bicycle, curvature~ : Double) -> Double {
  @math.atan(curvature * self.wheelbase)
}

///|
/// An Ackermann steering base: the inner and outer front wheels turn by different
/// angles about a common centre.
#derive(Debug)
pub(all) struct Ackermann {
  wheelbase : Double
  track : Double
}

///|
/// An Ackermann base with the given wheelbase and track.
pub fn Ackermann::new(
  wheelbase~ : Double,
  track~ : Double,
) -> Ackermann raise @spec.Refused {
  if wheelbase <= 0.0 {
    raise @spec.Refused::Gain(got=wheelbase)
  }
  if track <= 0.0 {
    raise @spec.Refused::Gain(got=track)
  }
  { wheelbase, track, }
}

///|
pub impl @spec.Kinematics for Ackermann with fn forward(self, q) {
  let velocity = @spec.vget(q, 0)
  let steering = @spec.vget(q, 1)
  @spec.vof([velocity, 0.0, velocity * @math.tan(steering) / self.wheelbase])
}

///|
pub impl @spec.Kinematics for Ackermann with fn inverse(self, x, seed?) {
  ignore(seed)
  let velocity = @spec.vget(x, 0)
  let rotation = @spec.vget(x, 2)
  let steering = if velocity.abs() < 1.0e-12 {
    0.0
  } else {
    @math.atan(rotation * self.wheelbase / velocity)
  }
  @spec.vof([velocity, steering])
}

///|
pub extend Ackermann with @spec.Kinematics::{forward, inverse, jacobian}

///|
/// The inner and outer steering angles for a curvature: the wheel on the inside
/// of the turn has to turn further, by the angle its shorter radius demands.
pub fn Ackermann::angles(
  self : Ackermann,
  curvature~ : Double,
) -> (Double, Double) {
  if curvature.abs() < 1.0e-12 {
    return (0.0, 0.0)
  }
  let radius = 1.0 / curvature
  let inner = @math.atan(self.wheelbase / (radius.abs() - self.track / 2.0))
  let outer = @math.atan(self.wheelbase / (radius.abs() + self.track / 2.0))
  if curvature > 0.0 {
    (inner, outer)
  } else {
    (-inner, -outer)
  }
}

///|
/// A four-wheel mecanum base. The joint space is the four wheel speeds in the
/// order front left, front right, rear left, rear right, and the task space the
/// body twist `(vx, vy, omega)`.
#derive(Debug)
pub(all) struct Mecanum {
  wheel_radius : Double
  half_length : Double
  half_width : Double
}

///|
/// A mecanum base with the given wheel radius and half extents.
pub fn Mecanum::new(
  wheel_radius~ : Double,
  half_length~ : Double,
  half_width~ : Double,
) -> Mecanum raise @spec.Refused {
  if wheel_radius <= 0.0 {
    raise @spec.Refused::Gain(got=wheel_radius)
  }
  if half_length <= 0.0 || half_width <= 0.0 {
    raise @spec.Refused::Gain(got=half_length)
  }
  { wheel_radius, half_length, half_width, }
}

///|
pub impl @spec.Kinematics for Mecanum with fn forward(self, q) {
  let radius = self.wheel_radius
  let spread = self.half_length + self.half_width
  @spec.vof([
    radius *
    (@spec.vget(q, 0) + @spec.vget(q, 1) + @spec.vget(q, 2) + @spec.vget(q, 3)) /
    4.0,
    radius *
    (-@spec.vget(q, 0) + @spec.vget(q, 1) + @spec.vget(q, 2) - @spec.vget(q, 3)) /
    4.0,
    radius *
    (-@spec.vget(q, 0) + @spec.vget(q, 1) - @spec.vget(q, 2) + @spec.vget(q, 3)) /
    (4.0 * spread),
  ])
}

///|
pub impl @spec.Kinematics for Mecanum with fn inverse(self, x, seed?) {
  ignore(seed)
  let radius = self.wheel_radius
  let spread = self.half_length + self.half_width
  let vx = @spec.vget(x, 0)
  let vy = @spec.vget(x, 1)
  let rotation = @spec.vget(x, 2)
  @spec.vof([
    (vx - vy - spread * rotation) / radius,
    (vx + vy + spread * rotation) / radius,
    (vx + vy - spread * rotation) / radius,
    (vx - vy + spread * rotation) / radius,
  ])
}

///|
pub extend Mecanum with @spec.Kinematics::{forward, inverse, jacobian}

///|
/// An omnidirectional base with three or more driven wheels on a circle.
///
/// The wheels are mounted tangentially, so each one drives along `theta` and the
/// map from twist to wheel speeds is one row per wheel. With three wheels it
/// inverts exactly; with more the inverse is the least-squares one, which spreads
/// the effort over the wheels that can help.
#derive(Debug)
pub(all) struct Omnidirectional {
  wheel_radius : Double
  radius : Double
  angles : Array[Double]
}

///|
/// An omnidirectional base whose wheel `i` sits at `angles[i]` radians on a
/// circle of `radius`.
pub fn Omnidirectional::new(
  wheel_radius~ : Double,
  radius~ : Double,
  angles~ : ArrayView[Double],
) -> Omnidirectional raise @spec.Refused {
  if wheel_radius <= 0.0 {
    raise @spec.Refused::Gain(got=wheel_radius)
  }
  if radius <= 0.0 {
    raise @spec.Refused::Gain(got=radius)
  }
  if angles.length() < 3 {
    raise @spec.Refused::Dimension(got=angles.length(), want=3)
  }
  let copied = Array::make(angles.length(), 0.0)
  for i in 0..<angles.length() {
    copied[i] = angles[i]
  }
  { wheel_radius, radius, angles: copied, }
}

///|
pub impl @spec.Kinematics for Omnidirectional with fn forward(self, q) {
  // The least-squares twist that the wheel speeds best represent: the normal
  // equations of the wheel map, solved for three unknowns.
  let map = self.wheel_map()
  let transpose = @spec.mtrans(map)
  let normal = @spec.mmul(transpose, map)
  let right = @spec.vscale(@spec.mapply(transpose, q), self.wheel_radius)
  @spec.msolve_vec(normal, right) catch {
    _ => @spec.vzeros(3)
  }
}

///|
pub impl @spec.Kinematics for Omnidirectional with fn inverse(self, x, seed?) {
  ignore(seed)
  let map = self.wheel_map()
  let wheel_speeds = @spec.vscale(@spec.mapply(map, x), 1.0 / self.wheel_radius)
  wheel_speeds
}

///|
/// The matrix that turns a twist into the wheel surface speeds, one row per
/// wheel.
fn Omnidirectional::wheel_map(self : Omnidirectional) -> @vec.NDArray {
  let count = self.angles.length()
  let map = @spec.mzeros(count, 3)
  for i in 0..<count {
    let angle = self.angles[i]
    @spec.mset(map, i, 0, @math.cos(angle))
    @spec.mset(map, i, 1, @math.sin(angle))
    @spec.mset(map, i, 2, self.radius)
  }
  map
}

///|
pub extend Omnidirectional with @spec.Kinematics::{forward, inverse, jacobian}

///|
pub extend Bicycle with @debug.Debug::{to_repr}

///|
pub extend Ackermann with @debug.Debug::{to_repr}

///|
pub extend Mecanum with @debug.Debug::{to_repr}

///|
pub extend Omnidirectional with @debug.Debug::{to_repr}
