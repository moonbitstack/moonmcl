///|
/// A linear-quadratic regulator: the infinite-horizon gain for a discrete plant
/// and quadratic weights.
///
/// The control law is `u = -k (x - reference)`, so a regulator that drives the
/// plant to a setpoint is the same object as the one that drives it to zero.
pub(all) struct Lqr {
  gain : @vec.NDArray
}

///|
/// The infinite-horizon LQR for a discrete `(a, b)` pair. An element of `r` that
/// is not positive is refused: it would let the input be free.
pub fn lqr(
  a~ : @vec.NDArray,
  b~ : @vec.NDArray,
  q~ : @vec.NDArray,
  r~ : @vec.NDArray,
  iterations~ : Int32 = 2000,
  tolerance~ : Double = 1.0e-10,
) -> Lqr raise @spec.Refused {
  for i in 0..<@spec.mrows(r) {
    if @spec.mget(r, i, i) <= 0.0 {
      raise @spec.Refused::Gain(got=@spec.mget(r, i, i))
    }
  }
  let solution = dare(a~, b~, q~, r~, iterations~, tolerance~)
  { gain: solution.gain, }
}

///|
/// The gain matrix, for a caller that applies it itself.
pub fn Lqr::gain(self : Lqr) -> @vec.NDArray {
  self.gain
}

///|
pub impl @spec.Controller for Lqr with fn update(
  self,
  reference,
  measurement,
  dt,
) {
  ignore(dt)
  let error = @spec.vsub(measurement, reference)
  @spec.vscale(@spec.mapply(self.gain, error), -1.0)
}

///|
pub impl @spec.Controller for Lqr with fn reset(self) {
  ignore(self)
}

///|
pub extend Lqr with @spec.Controller::{update, reset}

///|
/// An LQR with an integral of the output error appended to the state.
///
/// The extra state is what removes a constant disturbance's offset: the
/// proportional part of an LQR leaves a standing error when the plant is pushed
/// by a bias, and the integrator integrates that error away. The integral acts on
/// the output `c x`, not on the whole state, because integrating a state the
/// input cannot reach independently would leave the augmented plant
/// unstabilisable.
pub(all) struct IntegralLqr {
  gain : @vec.NDArray
  state_dim : Int32
  output : @vec.NDArray
  dt : Double
  mut integral : @vec.NDArray
}

///|
/// The integral LQR for a discrete `(a, b)` pair with outputs `c`, accumulating
/// the output error at `dt` seconds.
pub fn integral_lqr(
  a~ : @vec.NDArray,
  b~ : @vec.NDArray,
  c~ : @vec.NDArray,
  q~ : @vec.NDArray,
  r~ : @vec.NDArray,
  integral_weight~ : @vec.NDArray,
  dt~ : Double,
  iterations~ : Int32 = 2000,
  tolerance~ : Double = 1.0e-10,
) -> IntegralLqr raise @spec.Refused {
  let n = @spec.mrows(a)
  if dt <= 0.0 {
    raise @spec.Refused::Range(got=dt, low=1.0e-12, high=1.0e12)
  }
  if @spec.mrows(integral_weight) != @spec.mrows(c) ||
    @spec.mcols(integral_weight) != @spec.mrows(c) {
    raise @spec.Refused::Dimension(
      got=@spec.mrows(integral_weight),
      want=@spec.mrows(c),
    )
  }
  if @spec.mcols(c) != n {
    raise @spec.Refused::Dimension(got=@spec.mcols(c), want=n)
  }
  let p = @spec.mrows(c)
  let zeros_state = @spec.mzeros(n, p)
  let upper_a = @spec.maugment(a, zeros_state)
  let lower_a = @spec.maugment(@spec.mscale(c, dt), @spec.meye(p))
  let a_aug = @spec.mstack(upper_a, lower_a)
  let b_aug = @spec.mstack(b, @spec.mzeros(p, @spec.mcols(b)))
  let q_aug = @spec.mstack(
    @spec.maugment(q, @spec.mzeros(n, p)),
    @spec.maugment(@spec.mzeros(p, n), integral_weight),
  )
  let solution = dare(a=a_aug, b=b_aug, q=q_aug, r~, iterations~, tolerance~)
  {
    gain: solution.gain,
    state_dim: n,
    output: c,
    dt,
    integral: @spec.vzeros(p),
  }
}

///|
/// The gain matrix over `[state; integral]`.
pub fn IntegralLqr::gain(self : IntegralLqr) -> @vec.NDArray {
  self.gain
}

///|
pub impl @spec.Controller for IntegralLqr with fn update(
  self,
  reference,
  measurement,
  dt,
) {
  let n = self.state_dim
  let p = @spec.mrows(self.output)
  let error = @spec.vsub(measurement, reference)
  let projected = @spec.mapply(self.output, error)
  for i in 0..<p {
    @spec.vset(
      self.integral,
      i,
      @spec.vget(self.integral, i) + @spec.vget(projected, i) * dt,
    )
  }
  let proportional = @spec.mblock(
    self.gain,
    row=0,
    col=0,
    height=@spec.mrows(self.gain),
    width=n,
  )
  let integral = @spec.mblock(
    self.gain,
    row=0,
    col=n,
    height=@spec.mrows(self.gain),
    width=p,
  )
  @spec.vscale(
    @spec.vadd(
      @spec.mapply(proportional, error),
      @spec.mapply(integral, self.integral),
    ),
    -1.0,
  )
}

///|
pub impl @spec.Controller for IntegralLqr with fn reset(self) {
  for i in 0..<@spec.vlen(self.integral) {
    @spec.vset(self.integral, i, 0.0)
  }
}

///|
pub extend IntegralLqr with @spec.Controller::{update, reset}
