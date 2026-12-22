// Tests for the estimation package. The linear filter is checked against its own
// recursion on a plant whose answer is known; the filters over `Model` are
// checked with a plant defined here, which is also the proof that a plant
// written outside this library works with them unchanged.

///|
fn refused(f : () -> Unit raise @spec.Refused) -> @spec.Refused? {
  try {
    f()
    None
  } catch {
    e => Some(e)
  }
}

///|
fn close(a : Double, b : Double, tolerance~ : Double = 1.0e-9) -> Bool {
  (a - b).abs() <= tolerance
}

// --- a plant defined outside the library ----------------------------------

///|
/// A pendulum with viscous damping, integrated one step at a time. It exists only
/// to prove that the filters take a plant they have never seen.
pub struct Pendulum {
  length : Double
  damping : Double
}

///|
pub impl @spec.Model for Pendulum with fn step(self, x, u, dt) {
  let theta = @spec.vget(x, 0)
  let omega = @spec.vget(x, 1)
  let acceleration = -9.81 / self.length * @math.sin(theta) -
    self.damping * omega +
    @spec.vget(u, 0)
  @spec.vof([theta + omega * dt, omega + acceleration * dt])
}

///|
pub impl @spec.Model for Pendulum with fn observe(self, x) {
  ignore(self)
  @spec.vof([@spec.vget(x, 0)])
}

///|
pub extend Pendulum with @spec.Model::{
  step,
  observe,
  step_jacobian,
  observe_jacobian,
}

// --- linear Kalman filter -------------------------------------------------

///|
/// A constant-velocity model sampled at `dt` with a position measurement.
fn constant_velocity(dt : Double) -> @spec.StateSpace {
  {
    a: @spec.mof([[1.0, dt], [0.0, 1.0]]),
    b: @spec.mof([[0.5 * dt * dt], [dt]]),
    c: @spec.mof([[1.0, 0.0]]),
    d: @spec.mzeros(1, 1),
    dt: Some(dt),
  }
}

///|
test "kalman tracks a constant velocity" {
  let filter = @estimation.Kalman::new(
    model=constant_velocity(0.1),
    process=@spec.mdiag(@spec.vof([1.0e-4, 1.0e-4])),
    measurement=@spec.mof([[1.0e-2]]),
    state=@spec.vof([0.0, 0.0]),
    covariance=@spec.meye(2),
  )
  // A body moving at 2 m/s from the origin, measured every period.
  let mut truth = @spec.vof([0.0, 2.0])
  let model = constant_velocity(0.1)
  for _ in 0..<50 {
    truth = model.step(truth, @spec.vof([0.0]), 0.1)
    filter.predict(@spec.vof([0.0]), 0.1)
    filter.correct(@spec.vof([@spec.vget(truth, 0)]))
  }
  assert_eq(
    close(@spec.vget(filter.state(), 0), @spec.vget(truth, 0), tolerance=1.0e-2),
    true,
  )
  assert_eq(close(@spec.vget(filter.state(), 1), 2.0, tolerance=1.0e-2), true)
}

///|
test "kalman keeps its covariance symmetric and shrinking" {
  let filter = @estimation.Kalman::new(
    model=constant_velocity(0.1),
    process=@spec.mdiag(@spec.vof([1.0e-4, 1.0e-4])),
    measurement=@spec.mof([[1.0e-2]]),
    state=@spec.vof([0.0, 0.0]),
    covariance=@spec.meye(2),
  )
  for k in 0..<20 {
    filter.predict(@spec.vof([0.0]), 0.1)
    filter.correct(@spec.vof([k.to_double() * 0.2]))
  }
  let covariance = filter.covariance()
  assert_eq(
    (@spec.mget(covariance, 0, 1) - @spec.mget(covariance, 1, 0)).abs() <
    1.0e-15,
    true,
  )
  assert_eq(@spec.mget(covariance, 0, 0) < 1.0, true)
}

///|
test "kalman refuses a continuous plant" {
  let continuous = @spec.StateSpace::continuous(
    a=@spec.mof([[0.0, 1.0], [0.0, 0.0]]),
    b=@spec.mof([[0.0], [1.0]]),
    c=@spec.mof([[1.0, 0.0]]),
    d=@spec.mzeros(1, 1),
  )
  match
    refused(fn() raise @spec.Refused {
      ignore(
        @estimation.Kalman::new(
          model=continuous,
          process=@spec.meye(2),
          measurement=@spec.mof([[1.0]]),
          state=@spec.vof([0.0, 0.0]),
          covariance=@spec.meye(2),
        ),
      )
    }) {
    Some(@spec.Refused::Unreachable) => ()
    _ => abort("expected Unreachable")
  }
}

// --- extended, unscented and particle filters -----------------------------

///|
/// The filters all see the same pendulum and the same measurement of its angle.
fn pendulum_start() -> @vec.NDArray {
  @spec.vof([0.5, 0.0])
}

///|
test "extended kalman follows a pendulum" {
  let model : &@spec.Model = Pendulum::{ length: 1.0, damping: 0.1, }
  let filter = @estimation.ExtendedKalman::new(
    model~,
    process=@spec.mdiag(@spec.vof([1.0e-6, 1.0e-6])),
    measurement=@spec.mof([[1.0e-4]]),
    state=@spec.vof([0.0, 0.0]),
    covariance=@spec.meye(2),
  )
  let mut truth = pendulum_start()
  for _ in 0..<40 {
    truth = model.step(truth, @spec.vof([0.0]), 0.01)
    filter.predict(@spec.vof([0.0]), 0.01)
    filter.correct(@spec.vof([@spec.vget(truth, 0)]))
  }
  assert_eq(
    close(@spec.vget(filter.state(), 0), @spec.vget(truth, 0), tolerance=1.0e-2),
    true,
  )
}

///|
test "unscented kalman follows a pendulum" {
  let model : &@spec.Model = Pendulum::{ length: 1.0, damping: 0.1, }
  let filter = @estimation.UnscentedKalman::new(
    model~,
    process=@spec.mdiag(@spec.vof([1.0e-6, 1.0e-6])),
    measurement=@spec.mof([[1.0e-4]]),
    state=@spec.vof([0.0, 0.0]),
    covariance=@spec.meye(2),
  )
  let mut truth = pendulum_start()
  for _ in 0..<40 {
    truth = model.step(truth, @spec.vof([0.0]), 0.01)
    filter.predict(@spec.vof([0.0]), 0.01)
    filter.correct(@spec.vof([@spec.vget(truth, 0)]))
  }
  assert_eq(
    close(@spec.vget(filter.state(), 0), @spec.vget(truth, 0), tolerance=1.0e-2),
    true,
  )
}

///|
test "particle filter follows a pendulum with a seeded generator" {
  let model : &@spec.Model = Pendulum::{ length: 1.0, damping: 0.1, }
  let rng = @rand.seeded(b"\x01\x02\x03\x04\x05\x06\x07\x08")
  let filter = @estimation.ParticleFilter::new(
    model~,
    process=@spec.mdiag(@spec.vof([1.0e-6, 1.0e-6])),
    measurement=@spec.mof([[1.0e-4]]),
    state=@spec.vof([0.0, 0.0]),
    covariance=@spec.mdiag(@spec.vof([0.25, 0.25])),
    rng~,
    samples=500,
  )
  let mut truth = pendulum_start()
  for _ in 0..<40 {
    truth = model.step(truth, @spec.vof([0.0]), 0.01)
    filter.predict(@spec.vof([0.0]), 0.01)
    filter.correct(@spec.vof([@spec.vget(truth, 0)]))
  }
  assert_eq(
    close(@spec.vget(filter.state(), 0), @spec.vget(truth, 0), tolerance=5.0e-2),
    true,
  )
}

///|
test "particle filter refuses a cloud that is too small" {
  let model : &@spec.Model = Pendulum::{ length: 1.0, damping: 0.1, }
  let rng = @rand.seeded(b"\x01\x02\x03\x04\x05\x06\x07\x08")
  match
    refused(fn() raise @spec.Refused {
      ignore(
        @estimation.ParticleFilter::new(
          model~,
          process=@spec.meye(2),
          measurement=@spec.mof([[1.0]]),
          state=@spec.vof([0.0, 0.0]),
          covariance=@spec.meye(2),
          rng~,
          samples=1,
        ),
      )
    }) {
    Some(@spec.Refused::Range(_)) => ()
    _ => abort("expected Range")
  }
}

// --- single-axis trackers -------------------------------------------------

///|
test "complementary filter follows the measurement when the rate is wrong" {
  let filter = @estimation.Complementary::new(alpha=0.9, angle=0.0)
  // The gyro claims nothing is moving; the measurement says 1 radian.
  for _ in 0..<200 {
    ignore(filter.update(rate=0.0, measurement=1.0, dt=0.01))
  }
  assert_eq(close(filter.angle(), 1.0, tolerance=1.0e-3), true)
}

///|
test "complementary filter integrates the rate" {
  let filter = @estimation.Complementary::new(alpha=1.0, angle=0.0)
  for _ in 0..<100 {
    ignore(filter.update(rate=1.0, measurement=0.0, dt=0.01))
  }
  assert_eq(close(filter.angle(), 1.0, tolerance=1.0e-9), true)
}

///|
test "alpha beta gamma recovers a constant acceleration" {
  let tracker = @estimation.AlphaBetaGamma::new(
    alpha=0.5,
    beta=0.2,
    gamma=0.02,
    position=0.0,
  )
  let dt = 0.02
  let mut truth = 0.0
  let mut velocity = 0.0
  let acceleration = 2.0
  let mut sample = @spec.Sample::still(0.0)
  for _ in 0..<500 {
    velocity = velocity + acceleration * dt
    truth = truth + velocity * dt
    sample = tracker.update(measurement=truth, dt~)
  }
  assert_eq(close(sample.position, truth, tolerance=1.0e-2), true)
  assert_eq(close(sample.velocity, velocity, tolerance=5.0e-2), true)
  assert_eq(close(sample.acceleration, acceleration, tolerance=5.0e-1), true)
}

// --- smoothing ------------------------------------------------------------

///|
test "rts smoothing does not grow the covariance" {
  let dt = 0.1
  let filter = @estimation.Kalman::new(
    model=constant_velocity(dt),
    process=@spec.mdiag(@spec.vof([1.0e-2, 1.0e-2])),
    measurement=@spec.mof([[1.0e-1]]),
    state=@spec.vof([0.0, 0.0]),
    covariance=@spec.meye(2),
  )
  let states = Array::make(10, @spec.vzeros(2))
  let covariances = Array::make(10, @spec.meye(2))
  for k in 0..<10 {
    filter.predict(@spec.vof([0.0]), dt)
    // A noisy measurement of a body moving at 1 m/s.
    let noise = if k % 2 == 0 { 0.05 } else { -0.05 }
    filter.correct(@spec.vof([1.0 * dt * k.to_double() + noise]))
    states[k] = filter.state()
    covariances[k] = filter.covariance()
  }
  let (smoothed_states, smoothed_covariances) = @estimation.rts(
    states~,
    covariances~,
    transitions=Array::make(9, constant_velocity(dt).a),
    process=@spec.mdiag(@spec.vof([1.0e-2, 1.0e-2])),
  )
  assert_eq(smoothed_states.length(), 10)
  for k in 0..<10 {
    assert_eq(
      @spec.mget(smoothed_covariances[k], 0, 0) <=
      @spec.mget(covariances[k], 0, 0) + 1.0e-12,
      true,
    )
  }
}

///|
test "unscented transform reproduces the variance of a square" {
  // A unit normal through y = x^2 has a mean of one and a variance of two; the
  // sigma point weights are what reproduce both, so this is the test that holds
  // the weights in place.
  let squarer : &@spec.Model = Squarer::{ }
  let filter = @estimation.UnscentedKalman::new(
    model=squarer,
    process=@spec.mof([[0.0]]),
    measurement=@spec.mof([[1.0]]),
    state=@spec.vof([0.0]),
    covariance=@spec.mof([[1.0]]),
    config=@estimation.UnscentedConfig::{ alpha: 0.5, beta: 2.0, kappa: 0.0, },
  )
  filter.predict(@spec.vof([0.0]), 1.0)
  assert_eq(close(@spec.vget(filter.state(), 0), 1.0, tolerance=1.0e-9), true)
  let variance = @spec.mget(filter.covariance(), 0, 0)
  if !close(variance, 2.0, tolerance=1.0e-9) {
    fail("variance " + variance.to_string())
  }
}

///|
/// A plant whose one step squares its state, which is the smallest map that tells
/// the sigma point weights apart.
pub struct Squarer {}

///|
pub impl @spec.Model for Squarer with fn step(self, x, u, dt) {
  ignore(self)
  ignore(u)
  ignore(dt)
  let x0 = @spec.vget(x, 0)
  @spec.vof([x0 * x0])
}

///|
pub impl @spec.Model for Squarer with fn observe(self, x) {
  ignore(self)
  @spec.vof([@spec.vget(x, 0)])
}

///|
pub extend Squarer with @spec.Model::{
  step,
  observe,
  step_jacobian,
  observe_jacobian,
}
