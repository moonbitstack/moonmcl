// The two ways a plant enters this library: as a linear state-space record or
// as a pair of functions with an integrator. Both implement `Model`, so nothing
// downstream cares which one it was handed.

///|
/// Which rule turns a continuous state matrix into a discrete one.
#derive(Debug)
pub(all) enum Discretize {
  /// Zero-order hold: the input is held over the period.
  Zoh
  /// Forward Euler: `a_d = i + a * dt`.
  ForwardEuler
  /// Tustin: bilinear trapezoidal rule preserving left-half-plane stability.
  Tustin
}

///|
/// A linear time-invariant plant, `x' = a x + b u`, `y = c x + d u`.
#derive(Debug)
pub(all) struct StateSpace {
  a : @vec.NDArray
  b : @vec.NDArray
  c : @vec.NDArray
  d : @vec.NDArray
  dt : Double?
}

///|
/// A continuous linear state-space plant.
pub fn StateSpace::continuous(
  a~ : @vec.NDArray,
  b~ : @vec.NDArray,
  c~ : @vec.NDArray,
  d~ : @vec.NDArray,
) -> StateSpace raise Refused {
  validate_shapes(a, b, c, d)
  { a, b, c, d, dt: None, }
}

///|
/// A plant already discretised at `dt` seconds.
pub fn StateSpace::discrete(
  a~ : @vec.NDArray,
  b~ : @vec.NDArray,
  c~ : @vec.NDArray,
  d~ : @vec.NDArray,
  dt~ : Double,
) -> StateSpace raise Refused {
  validate_shapes(a, b, c, d)
  if dt <= 0.0 {
    raise Refused::Range(got=dt, low=1.0e-12, high=1.0e12)
  }
  { a, b, c, d, dt: Some(dt), }
}

///|
fn validate_shapes(
  a : @vec.NDArray,
  b : @vec.NDArray,
  c : @vec.NDArray,
  d : @vec.NDArray,
) -> Unit raise Refused {
  if mrows(a) != mcols(a) {
    raise Refused::Dimension(got=mcols(a), want=mrows(a))
  }
  if mrows(b) != mrows(a) {
    raise Refused::Dimension(got=mrows(b), want=mrows(a))
  }
  if mcols(c) != mcols(a) {
    raise Refused::Dimension(got=mcols(c), want=mcols(a))
  }
  if mrows(d) != mrows(c) || mcols(d) != mcols(b) {
    raise Refused::Dimension(got=mrows(d), want=mrows(c))
  }
}

///|
/// Whether the record is already discrete.
pub fn StateSpace::is_discrete(self : StateSpace) -> Bool {
  self.dt is Some(_)
}

///|
/// Discretises the continuous plant at period `dt`.
pub fn StateSpace::discretize(
  self : StateSpace,
  dt~ : Double,
  discretize~ : Discretize = Zoh,
) -> StateSpace raise Refused {
  if dt <= 0.0 {
    raise Refused::Range(got=dt, low=1.0e-12, high=1.0e12)
  }
  match self.dt {
    Some(existing) =>
      if (existing - dt).abs() <= 1.0e-12 * dt {
        return self
      } else {
        raise Refused::Range(got=dt, low=existing, high=existing)
      }
    None => ()
  }
  let n = mrows(self.a)
  let m = mcols(self.b)
  let (a_d, b_d) = match discretize {
    Zoh => {
      let augmented = mstack(maugment(self.a, self.b), mzeros(m, n + m))
      let scaled = mscale(augmented, dt)
      let e = mexpm(scaled)
      (
        mblock(e, row=0, col=0, height=n, width=n),
        mblock(e, row=0, col=n, height=n, width=m),
      )
    }
    ForwardEuler => (madd(meye(n), mscale(self.a, dt)), mscale(self.b, dt))
    Tustin => {
      let half = dt / 2.0
      let shifted = msub(meye(n), mscale(self.a, half))
      let leading = madd(meye(n), mscale(self.a, half))
      let a_d = msolve(shifted, leading)
      let b_d = msolve(shifted, mscale(self.b, dt))
      (a_d, b_d)
    }
  }
  { a: a_d, b: b_d, c: self.c, d: self.d, dt: Some(dt), }
}

///|
/// One period of the plant.
pub impl Model for StateSpace with fn step(self, x, u, dt) {
  match self.dt {
    Some(_) => vadd(mapply(self.a, x), mapply(self.b, u))
    None => {
      let derivative = vadd(mapply(self.a, x), mapply(self.b, u))
      vadd(x, vscale(derivative, dt))
    }
  }
}

///|
/// The measurement the plant's outputs give for a state.
pub impl Model for StateSpace with fn observe(self, x) {
  mapply(self.c, x)
}

///|
/// How `Dynamics` integrates its derivative.
#derive(Debug)
pub(all) enum Integrator {
  /// One evaluation at the start of the period.
  Euler
  /// Two evaluations, at the start and the middle.
  Midpoint
  /// Four evaluations, the classical fourth-order rule.
  Rk4
}

///|
/// A nonlinear plant given as a derivative and an output map.
pub(all) struct Dynamics {
  f : (@vec.NDArray, @vec.NDArray, Double) -> @vec.NDArray
  h : (@vec.NDArray) -> @vec.NDArray
  integrator : Integrator
}

///|
/// A nonlinear plant integrated with RK4 unless told otherwise.
pub fn Dynamics::new(
  f~ : (@vec.NDArray, @vec.NDArray, Double) -> @vec.NDArray,
  h~ : (@vec.NDArray) -> @vec.NDArray,
  integrator~ : Integrator = Rk4,
) -> Dynamics {
  { f, h, integrator, }
}

///|
fn Dynamics::derivative(
  self : Dynamics,
  x : @vec.NDArray,
  u : @vec.NDArray,
  dt : Double,
) -> @vec.NDArray {
  (self.f)(x, u, dt)
}

///|
/// One period of the plant, integrated with the chosen rule.
pub impl Model for Dynamics with fn step(self, x, u, dt) {
  match self.integrator {
    Euler => vadd(x, vscale(self.derivative(x, u, dt), dt))
    Midpoint => {
      let k1 = self.derivative(x, u, dt)
      let k2 = self.derivative(vadd(x, vscale(k1, dt / 2.0)), u, dt)
      vadd(x, vscale(k2, dt))
    }
    Rk4 => {
      let k1 = self.derivative(x, u, dt)
      let k2 = self.derivative(vadd(x, vscale(k1, dt / 2.0)), u, dt)
      let k3 = self.derivative(vadd(x, vscale(k2, dt / 2.0)), u, dt)
      let k4 = self.derivative(vadd(x, vscale(k3, dt)), u, dt)
      let weighted = vscale(
        vadd(vadd(k1, vscale(k2, 2.0)), vadd(vscale(k3, 2.0), k4)),
        dt / 6.0,
      )
      vadd(x, weighted)
    }
  }
}

///|
/// The measurement the output map gives.
pub impl Model for Dynamics with fn observe(self, x) {
  (self.h)(x)
}

///|
impl @debug.Debug for Dynamics with fn to_repr(self) {
  let name = match self.integrator {
    Euler => "Euler"
    Midpoint => "Midpoint"
    Rk4 => "Rk4"
  }
  @debug.Repr::literal("Dynamics(" + name + ")")
}

///|
pub extend Dynamics with @debug.Debug::{to_repr}

///|
pub extend Discretize with @debug.Debug::{to_repr}

///|
pub extend StateSpace with @debug.Debug::{to_repr}

///|
pub extend Integrator with @debug.Debug::{to_repr}

///|
pub extend StateSpace with Model::{
  step,
  observe,
  step_jacobian,
  observe_jacobian,
}

///|
pub extend Dynamics with Model::{step, observe, step_jacobian, observe_jacobian}
