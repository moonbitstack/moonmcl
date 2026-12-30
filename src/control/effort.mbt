// Two model-based laws: computed torque, which cancels the mechanism's own
// dynamics and then closes a joint-space loop on what is left, and impedance
// control, which gives the tool a mass-spring-damper behaviour instead of a
// position.

///|
/// A computed-torque law: the inertia and gravity of the mechanism plus a
/// proportional-derivative correction in joint space.
///
/// `inertia` and `gravity` are supplied by the caller because the mass matrix of
/// a mechanism belongs to the mechanism, not to the controller; a model that has
/// them can pass them straight in, and a model that does not can pass an identity
/// and get plain joint-space feedback.
pub(all) struct ComputedTorque {
  inertia : (@vec.NDArray) -> @vec.NDArray
  gravity : (@vec.NDArray) -> @vec.NDArray
  kp : Double
  kd : Double
}

///|
/// A computed-torque law with the given gains.
pub fn ComputedTorque::new(
  inertia~ : (@vec.NDArray) -> @vec.NDArray,
  gravity~ : (@vec.NDArray) -> @vec.NDArray,
  kp~ : Double = 1.0,
  kd~ : Double = 1.0,
) -> ComputedTorque raise @spec.Refused {
  if kp < 0.0 {
    raise @spec.Refused::Gain(got=kp)
  }
  if kd < 0.0 {
    raise @spec.Refused::Gain(got=kd)
  }
  { inertia, gravity, kp, kd, }
}

///|
/// The effort that tracks the desired joint motion.
pub fn ComputedTorque::effort(
  self : ComputedTorque,
  q~ : @vec.NDArray,
  qd~ : @vec.NDArray,
  q_desired~ : @vec.NDArray,
  qd_desired~ : @vec.NDArray,
  qdd_desired~ : @vec.NDArray,
) -> @vec.NDArray raise @spec.Refused {
  let n = @spec.vlen(q)
  if @spec.vlen(q_desired) != n ||
    @spec.vlen(qd) != n ||
    @spec.vlen(qd_desired) != n ||
    @spec.vlen(qdd_desired) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(q_desired), want=n)
  }
  let error = @spec.vsub(q_desired, q)
  let rate = @spec.vsub(qd_desired, qd)
  let acceleration = @spec.vadd(
    @spec.vadd(qdd_desired, @spec.vscale(error, self.kp)),
    @spec.vscale(rate, self.kd),
  )
  @spec.vadd(@spec.mapply((self.inertia)(q), acceleration), (self.gravity)(q))
}

///|
/// The inertia alone, for a caller that wants the model part without the loop.
pub fn ComputedTorque::inertia_of(
  self : ComputedTorque,
  q~ : @vec.NDArray,
) -> @vec.NDArray {
  (self.inertia)(q)
}

///|
impl @debug.Debug for ComputedTorque with fn to_repr(self) {
  @debug.Repr::literal(
    "ComputedTorque(kp: " +
    self.kp.to_string() +
    ", kd: " +
    self.kd.to_string() +
    ")",
  )
}

///|
pub extend ComputedTorque with @debug.Debug::{to_repr}

///|
/// An impedance controller: a mass-spring-damper between the tool and the
/// target, with the contact force measured rather than modelled.
///
/// The rendered position follows the admittance `m x'' = f_ext - d x' - k (x - x_d)`
/// and the effort returned is the spring-damper wrench at that position, so a
/// tool pushed off its target yields and then returns.
#derive(Debug)
pub(all) struct Impedance {
  mass : Double
  damping : Double
  stiffness : Double
  mut position : @vec.NDArray
  mut velocity : @vec.NDArray
}

///|
/// An impedance from its three parameters and the starting position.
pub fn Impedance::new(
  mass~ : Double,
  damping~ : Double,
  stiffness~ : Double,
  start~ : @vec.NDArray,
) -> Impedance raise @spec.Refused {
  if mass <= 0.0 {
    raise @spec.Refused::Gain(got=mass)
  }
  if damping < 0.0 || stiffness < 0.0 {
    raise @spec.Refused::Gain(
      got=if damping < 0.0 { damping } else { stiffness },
    )
  }
  {
    mass,
    damping,
    stiffness,
    position: @spec.vclone(start),
    velocity: @spec.vzeros(@spec.vlen(start)),
  }
}

///|
/// The rendered position, which is where the tool actually is under a contact
/// force.
pub fn Impedance::position(self : Impedance) -> @vec.NDArray {
  self.position
}

///|
/// The wrench to command for one period.
pub fn Impedance::effort(
  self : Impedance,
  target~ : @vec.NDArray,
  external~ : @vec.NDArray,
  dt~ : Double,
) -> @vec.NDArray {
  let n = @spec.vlen(self.position)
  let spring = @spec.vscale(@spec.vsub(target, self.position), self.stiffness)
  let damper = @spec.vscale(self.velocity, -self.damping)
  let force = @spec.vzeros(n)
  for i in 0..<n {
    @spec.vset(force, i, @spec.vget(spring, i) + @spec.vget(damper, i))
  }
  let acceleration = @spec.vzeros(n)
  for i in 0..<n {
    @spec.vset(
      acceleration,
      i,
      (@spec.vget(external, i) + @spec.vget(spring, i) + @spec.vget(damper, i)) /
      self.mass,
    )
  }
  for i in 0..<n {
    @spec.vset(
      self.velocity,
      i,
      @spec.vget(self.velocity, i) + @spec.vget(acceleration, i) * dt,
    )
    @spec.vset(
      self.position,
      i,
      @spec.vget(self.position, i) + @spec.vget(self.velocity, i) * dt,
    )
  }
  force
}

///|
/// Six-dimensional Cartesian operational-space impedance controller on `SE(3)`.
///
/// Computes a restoring wrench `[fx, fy, fz, tx, ty, tz]` from the tangent-space
/// pose error `e = log(desired^-1 * current)` and body twist `twist`, using
/// linear/angular stiffness and damping gains.
#derive(Debug)
pub(all) struct CartesianImpedance {
  stiffness_lin : Double
  stiffness_ang : Double
  damping_lin : Double
  damping_ang : Double
}

///|
/// Creates a `CartesianImpedance` controller with validated non-negative gains.
pub fn CartesianImpedance::new(
  stiffness_lin~ : Double = 100.0,
  stiffness_ang~ : Double = 20.0,
  damping_lin~ : Double = 20.0,
  damping_ang~ : Double = 4.0,
) -> CartesianImpedance raise @spec.Refused {
  if stiffness_lin < 0.0 {
    raise @spec.Refused::Gain(got=stiffness_lin)
  }
  if stiffness_ang < 0.0 {
    raise @spec.Refused::Gain(got=stiffness_ang)
  }
  if damping_lin < 0.0 {
    raise @spec.Refused::Gain(got=damping_lin)
  }
  if damping_ang < 0.0 {
    raise @spec.Refused::Gain(got=damping_ang)
  }
  { stiffness_lin, stiffness_ang, damping_lin, damping_ang, }
}

///|
/// Computes the 6D Cartesian restoring wrench `[fx, fy, fz, tx, ty, tz]` for
/// `current` pose, `desired` pose, and current body twist `(vx, vy, vz, wx, wy, wz)`.
pub fn CartesianImpedance::wrench(
  self : CartesianImpedance,
  current~ : @lie.Se3,
  desired~ : @lie.Se3,
  twist~ : @vec.NDArray,
) -> @vec.NDArray raise @spec.Refused {
  if @spec.vlen(twist) != 6 {
    raise @spec.Refused::Dimension(got=@spec.vlen(twist), want=6)
  }
  let (evx, evy, evz, ewx, ewy, ewz) = desired.inverse().compose(current).log()
  @spec.vof([
    -self.stiffness_lin * evx - self.damping_lin * @spec.vget(twist, 0),
    -self.stiffness_lin * evy - self.damping_lin * @spec.vget(twist, 1),
    -self.stiffness_lin * evz - self.damping_lin * @spec.vget(twist, 2),
    -self.stiffness_ang * ewx - self.damping_ang * @spec.vget(twist, 3),
    -self.stiffness_ang * ewy - self.damping_ang * @spec.vget(twist, 4),
    -self.stiffness_ang * ewz - self.damping_ang * @spec.vget(twist, 5),
  ])
}

///|
pub extend Impedance with @debug.Debug::{to_repr}

///|
pub extend CartesianImpedance with @debug.Debug::{to_repr}
