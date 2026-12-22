// The serial arms. The planar chain is the one that shows the whole method: an
// analytic Jacobian, and an inverse by damped least squares, which is what keeps
// the solve finite at a singularity instead of asking for an unbounded torque.

///|
/// A planar chain of `n` links. The joint space is the joint angles and the task
/// space the `(x, y)` of the tip.
#derive(Debug)
pub(all) struct PlanarArm {
  lengths : Array[Double]
}

///|
/// A planar arm with the given link lengths.
pub fn PlanarArm::new(
  lengths~ : ArrayView[Double],
) -> PlanarArm raise @spec.Refused {
  if lengths.length() == 0 {
    raise @spec.Refused::Empty
  }
  for i in 0..<lengths.length() {
    if lengths[i] <= 0.0 {
      raise @spec.Refused::Gain(got=lengths[i])
    }
  }
  let copied = Array::make(lengths.length(), 0.0)
  for i in 0..<lengths.length() {
    copied[i] = lengths[i]
  }
  { lengths: copied, }
}

///|
pub impl @spec.Kinematics for PlanarArm with fn forward(self, q) {
  let mut x = 0.0
  let mut y = 0.0
  let mut angle = 0.0
  for i in 0..<self.lengths.length() {
    angle = angle + @spec.vget(q, i)
    x = x + self.lengths[i] * @math.cos(angle)
    y = y + self.lengths[i] * @math.sin(angle)
  }
  @spec.vof([x, y])
}

///|
pub impl @spec.Kinematics for PlanarArm with fn inverse(self, x, seed?) {
  let start = match seed {
    Some(value) => value
    None => @spec.vzeros(self.lengths.length())
  }
  self.solve(target=x, seed=start)
}

///|
/// The analytic Jacobian of the arm at the joint angles `q`: how far the tip
/// moves for a small change in each joint.
///
/// Link `k` and everything outboard of it turn with joint `k`, so column `k` is
/// that joint's direction rotated by the total angle up to `k`, scaled by the
/// reach still in front of it. `Kinematics::jacobian` defaults to a central
/// difference; this is the same matrix in closed form.
pub fn PlanarArm::jacobian_analytic(
  self : PlanarArm,
  q : @vec.NDArray,
) -> @vec.NDArray {
  let n = self.lengths.length()
  let jacobian = @spec.mzeros(2, n)
  for k in 0..<n {
    let mut x = 0.0
    let mut y = 0.0
    // The links from k outwards move, and each one sits at the sum of every joint
    // up to it, including the ones before k.
    let mut angle = 0.0
    for i in 0..<k {
      angle = angle + @spec.vget(q, i)
    }
    for i in k..<n {
      angle = angle + @spec.vget(q, i)
      x = x - self.lengths[i] * @math.sin(angle)
      y = y + self.lengths[i] * @math.cos(angle)
    }
    @spec.mset(jacobian, 0, k, x)
    @spec.mset(jacobian, 1, k, y)
  }
  jacobian
}

///|
/// The joint angles that put the tip on `target`, by damped least squares.
///
/// The damping is what makes the solve usable near a singularity: without it the
/// Jacobian's inverse blows up and the joint velocities with it, which on a real
/// arm is a torque the drive cannot deliver. `damping` is the square of the
/// smallest singular value the solve allows.
pub fn PlanarArm::solve(
  self : PlanarArm,
  target~ : @vec.NDArray,
  seed~ : @vec.NDArray,
  iterations~ : Int32 = 200,
  damping~ : Double = 0.05,
  tolerance~ : Double = 1.0e-9,
) -> @vec.NDArray raise @spec.Refused {
  let n = self.lengths.length()
  if @spec.vlen(target) != 2 {
    raise @spec.Refused::Dimension(got=@spec.vlen(target), want=2)
  }
  if @spec.vlen(seed) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(seed), want=n)
  }
  let joint = @spec.vclone(seed)
  let squared = damping * damping
  for _ in 0..<iterations {
    let tip = self.forward(joint)
    let error = @spec.vsub(target, tip)
    if @spec.vnorm(error) <= tolerance {
      return joint
    }
    let jacobian = self.jacobian_analytic(joint)
    let jt = @spec.mtrans(jacobian)
    let system = @spec.madd(
      @spec.mmul(jacobian, jt),
      @spec.mscale(@spec.meye(2), squared),
    )
    let step = @spec.mapply(jt, @spec.msolve_vec(system, error)) catch {
      _ => raise @spec.Refused::Unreachable
    }
    for i in 0..<n {
      @spec.vset(joint, i, @spec.vget(joint, i) + @spec.vget(step, i))
    }
  }
  let error = @spec.vnorm(@spec.vsub(target, self.forward(joint)))
  if error > tolerance {
    raise @spec.Refused::Exceeded(limit=iterations, got=iterations)
  }
  joint
}

///|
pub extend PlanarArm with @spec.Kinematics::{forward, inverse, jacobian}

///|
/// A SCARA arm: two revolute joints about the vertical axis and one prismatic
/// joint along it.
#derive(Debug)
pub(all) struct Scara {
  upper_arm : Double
  forearm : Double
  vertical : Double
}

///|
/// A SCARA with the two link lengths and the vertical stroke.
pub fn Scara::new(
  upper_arm~ : Double,
  forearm~ : Double,
  vertical~ : Double,
) -> Scara raise @spec.Refused {
  if upper_arm <= 0.0 || forearm <= 0.0 {
    raise @spec.Refused::Gain(got=upper_arm)
  }
  if vertical <= 0.0 {
    raise @spec.Refused::Gain(got=vertical)
  }
  { upper_arm, forearm, vertical, }
}

///|
pub impl @spec.Kinematics for Scara with fn forward(self, q) {
  let first = @spec.vget(q, 0)
  let second = @spec.vget(q, 1)
  let reach = self.upper_arm + self.forearm
  ignore(reach)
  @spec.vof([
    self.upper_arm * @math.cos(first) + self.forearm * @math.cos(first + second),
    self.upper_arm * @math.sin(first) + self.forearm * @math.sin(first + second),
    @spec.vget(q, 2),
  ])
}

///|
pub impl @spec.Kinematics for Scara with fn inverse(self, x, seed?) {
  let px = @spec.vget(x, 0)
  let py = @spec.vget(x, 1)
  let reach = (px * px + py * py).sqrt()
  let longest = self.upper_arm + self.forearm
  let shortest = (self.upper_arm - self.forearm).abs()
  if reach > longest || reach < shortest {
    raise @spec.Refused::Unreachable
  }
  let cosine = (
      reach * reach -
      self.upper_arm * self.upper_arm -
      self.forearm * self.forearm
    ) /
    (2.0 * self.upper_arm * self.forearm)
  let clamped = if cosine > 1.0 {
    1.0
  } else if cosine < -1.0 {
    -1.0
  } else {
    cosine
  }
  let second = match seed {
    // The seed picks the elbow: a positive second joint is one configuration, a
    // negative one the other.
    Some(value) =>
      if @spec.vlen(value) > 1 && @spec.vget(value, 1) < 0.0 {
        -@math.acos(clamped)
      } else {
        @math.acos(clamped)
      }
    None => @math.acos(clamped)
  }
  let first = @math.atan2(py, px) -
    @math.atan2(
      self.forearm * @math.sin(second),
      self.upper_arm + self.forearm * @math.cos(second),
    )
  @spec.vof([first, second, @spec.vget(x, 2)])
}

///|
pub extend Scara with @spec.Kinematics::{forward, inverse, jacobian}

///|
pub extend PlanarArm with @debug.Debug::{to_repr}

///|
pub extend Scara with @debug.Debug::{to_repr}
