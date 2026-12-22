// A model-predictive controller holding a double integrator to a setpoint under
// an input limit, and the same plant under an LQR for comparison.
//
//     moon run src/examples/06-control

///|
#coverage.skip
fn main raise {
  let dt = 0.1
  let a = @spec.mof([[1.0, dt], [0.0, 1.0]])
  let b = @spec.mof([[0.5 * dt * dt], [dt]])
  let model = @mctl.StateSpace::discrete(
    a~,
    b~,
    c=@spec.meye(2),
    d=@spec.mzeros(2, 1),
    dt~,
  )
  let mpc = @mctl.Mpc::new(
    model~,
    state_weight=@spec.mdiag(@spec.vof([10.0, 1.0])),
    input_weight=@spec.mof([[1.0]]),
    config={
      horizon: 15,
      iterations: 500,
      penalty: 2.0,
      input: { low: -0.4, high: 0.4, },
      rate: { low: -10.0, high: 10.0, },
    },
  )
  let target = @spec.vof([1.0, 0.0])
  let mut state = @spec.vof([0.0, 0.0])
  for step in 0..<80 {
    let command = mpc.control(state~, target~)
    state = @spec.vadd(@spec.mapply(a, state), @spec.mapply(b, command))
    if step % 16 == 0 {
      println(
        "t=" +
        (step.to_double() * dt).to_string() +
        "  x=" +
        @spec.vget(state, 0).to_string() +
        "  v=" +
        @spec.vget(state, 1).to_string() +
        "  u=" +
        @spec.vget(command, 0).to_string(),
      )
    }
  }
}
