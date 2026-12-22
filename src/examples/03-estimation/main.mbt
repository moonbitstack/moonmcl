// An extended Kalman filter following a pendulum from a noisy angle measurement,
// with the plant written here rather than in the library.
//
//     moon run src/examples/03-estimation

///|
#coverage.skip
fn main raise {
  let model : &@spec.Model = Pendulum::{ length: 1.0, damping: 0.1, }
  let filter = @mctl.ExtendedKalman::new(
    model~,
    process=@spec.mdiag(@spec.vof([1.0e-4, 1.0e-4])),
    measurement=@spec.mof([[1.0e-2]]),
    state=@spec.vof([0.0, 0.0]),
    covariance=@spec.meye(2),
  )
  let mut truth = @spec.vof([0.6, 0.0])
  for step in 0..<200 {
    truth = model.step(truth, @spec.vof([0.0]), 0.01)
    // The sensor sees the angle with a little noise of its own.
    let noise = if step % 3 == 0 { 0.01 } else { -0.005 }
    filter.predict(@spec.vof([0.0]), 0.01)
    filter.correct(@spec.vof([@spec.vget(truth, 0) + noise]))
    if step % 40 == 0 {
      println(
        "step " +
        step.to_string() +
        "  true " +
        @spec.vget(truth, 0).to_string() +
        "  estimated " +
        @spec.vget(filter.state(), 0).to_string(),
      )
    }
  }
}

///|
/// A damped pendulum, integrated one step at a time.
pub struct Pendulum {
  length : Double
  damping : Double
}

///|
pub impl @spec.Model for Pendulum with fn step(self, x, u, dt) {
  ignore(u)
  let theta = @spec.vget(x, 0)
  let omega = @spec.vget(x, 1)
  let acceleration = -9.81 / self.length * @math.sin(theta) -
    self.damping * omega
  @spec.vof([theta + omega * dt, omega + acceleration * dt])
}

///|
pub impl @spec.Model for Pendulum with fn observe(self, x) {
  ignore(self)
  @spec.vof([@spec.vget(x, 0)])
}
