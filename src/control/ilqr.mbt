///|
/// The knobs of the iterative LQR.
///
/// `state_weight` and `input_weight` are the diagonal weights of the quadratic
/// cost: every state deviation costs `state_weight / 2` per unit squared and
/// every input `input_weight / 2`. `regularisation` is added to the input
/// Hessian so a direction the model cannot move stays solvable.
#derive(Debug)
pub(all) struct IlqrConfig {
  iterations : Int32
  tolerance : Double
  control : Output
  regularisation : Double
  state_weight : Double
  input_weight : Double
}

///|
/// The preset the iterative LQR runs with.
pub let ilqr_config : IlqrConfig = {
  iterations: 60,
  tolerance: 1.0e-6,
  control: output_unbounded,
  regularisation: 1.0e-6,
  state_weight: 1.0,
  input_weight: 1.0,
}

///|
/// The input sequence that drives `start` to `goal` over the horizon the initial
/// guess fixes.
///
/// The initial guess gives the horizon, the control dimension and the region the
/// solve starts in; the returned sequence has the same length. The backward pass
/// uses the model's state Jacobian and a central difference for the input one,
/// because a plant contract only promises the former.
pub fn ilqr(
  model~ : &@spec.Model,
  start~ : @vec.NDArray,
  goal~ : @vec.NDArray,
  controls~ : Array[@vec.NDArray],
  dt~ : Double,
  config~ : IlqrConfig = ilqr_config,
) -> Array[@vec.NDArray] raise @spec.Refused {
  let horizon = controls.length()
  if horizon == 0 {
    raise @spec.Refused::Empty
  }
  let n = @spec.vlen(start)
  if @spec.vlen(goal) != n {
    raise @spec.Refused::Dimension(got=@spec.vlen(goal), want=n)
  }
  let m = @spec.vlen(controls[0])
  let state_weight = @spec.mscale(@spec.meye(n), config.state_weight)
  let input_weight = @spec.mscale(@spec.meye(m), config.input_weight)
  let mut u = Array::make(horizon, @spec.vzeros(m))
  for k in 0..<horizon {
    u[k] = @spec.vclone(controls[k])
  }
  let mut x = rollout(model, start, u, dt)
  let mut cost = total_cost(x, u, goal, state_weight, input_weight)

  for _ in 0..<config.iterations {
    let (feedforward, feedback) = backward(
      model, x, u, goal, state_weight, input_weight, dt, config,
    )
    let mut improved = false
    let mut alpha = 1.0
    for _ in 0..<12 {
      let candidate = forward_pass(
        model, x, u, feedforward, feedback, alpha, dt, config,
      )
      let candidate_cost = total_cost(
        candidate.0,
        candidate.1,
        goal,
        state_weight,
        input_weight,
      )
      if candidate_cost < cost {
        x = candidate.0
        u = candidate.1
        let delta = cost - candidate_cost
        cost = candidate_cost
        improved = true
        if delta < config.tolerance {
          return u
        }
        break
      }
      alpha = alpha * 0.5
    }
    if !improved {
      break
    }
  }
  u
}

///|
/// The states the inputs produce, with the start prepended.
fn rollout(
  model : &@spec.Model,
  start : @vec.NDArray,
  controls : Array[@vec.NDArray],
  dt : Double,
) -> Array[@vec.NDArray] {
  let states = Array::make(controls.length() + 1, start)
  states[0] = start
  for k in 0..<controls.length() {
    states[k + 1] = model.step(states[k], controls[k], dt)
  }
  states
}

///|
/// The quadratic cost of a trajectory.
fn total_cost(
  states : Array[@vec.NDArray],
  controls : Array[@vec.NDArray],
  goal : @vec.NDArray,
  state_weight : @vec.NDArray,
  input_weight : @vec.NDArray,
) -> Double {
  let mut total = 0.0
  for k in 0..<controls.length() {
    let deviation = @spec.vsub(states[k], goal)
    total += 0.5 * @spec.vdot(deviation, @spec.mapply(state_weight, deviation))
    total += 0.5 *
      @spec.vdot(controls[k], @spec.mapply(input_weight, controls[k]))
  }
  let last = @spec.vsub(states[states.length() - 1], goal)
  total + 0.5 * @spec.vdot(last, @spec.mapply(state_weight, last))
}

///|
/// The backward pass: a feedforward term and a feedback gain per period.
fn backward(
  model : &@spec.Model,
  states : Array[@vec.NDArray],
  controls : Array[@vec.NDArray],
  goal : @vec.NDArray,
  state_weight : @vec.NDArray,
  input_weight : @vec.NDArray,
  dt : Double,
  config : IlqrConfig,
) -> (Array[@vec.NDArray], Array[@vec.NDArray]) raise @spec.Refused {
  let horizon = controls.length()
  let n = @spec.vlen(goal)
  let m = @spec.vlen(controls[0])
  let feedforward = Array::make(horizon, @spec.vzeros(m))
  let feedback = Array::make(horizon, @spec.mzeros(m, n))
  let mut vx = @spec.mapply(state_weight, @spec.vsub(states[horizon], goal))
  let mut vxx = state_weight
  for k in (horizon - 1)>=..0 {
    let a = model.step_jacobian(states[k], controls[k], dt)
    let b = control_jacobian(model, states[k], controls[k], dt)
    let lx = @spec.mapply(state_weight, @spec.vsub(states[k], goal))
    let lu = @spec.mapply(input_weight, controls[k])
    let at = @spec.mtrans(a)
    let bt = @spec.mtrans(b)
    let qx = @spec.vadd(lx, @spec.mapply(at, vx))
    let qu = @spec.vadd(lu, @spec.mapply(bt, vx))
    let qxx = @spec.madd(state_weight, @spec.mmul(@spec.mmul(at, vxx), a))
    let quu = @spec.madd(
      @spec.madd(input_weight, @spec.mmul(@spec.mmul(bt, vxx), b)),
      @spec.mscale(@spec.meye(m), config.regularisation),
    )
    let qux = @spec.mmul(@spec.mmul(bt, vxx), a)
    let step_term = @spec.msolve_vec(quu, @spec.vscale(qu, -1.0))
    let gain = @spec.msolve(quu, @spec.mscale(qux, -1.0))
    feedforward[k] = step_term
    feedback[k] = gain
    let kt = @spec.mtrans(gain)
    let kt_quu = @spec.mmul(kt, quu)
    let quxt = @spec.mtrans(qux)
    vx = @spec.vadd(
      @spec.vadd(qx, @spec.mapply(kt_quu, step_term)),
      @spec.vadd(@spec.mapply(kt, qu), @spec.mapply(quxt, step_term)),
    )
    vxx = @spec.madd(
      @spec.madd(qxx, @spec.mmul(kt_quu, gain)),
      @spec.madd(@spec.mmul(kt, qux), @spec.mmul(quxt, gain)),
    )
    ignore(n)
  }
  (feedforward, feedback)
}

///|
/// The state trajectory the updated inputs produce, with the feedforward step
/// scaled by `alpha` and the feedback taken about the previous trajectory.
fn forward_pass(
  model : &@spec.Model,
  states : Array[@vec.NDArray],
  controls : Array[@vec.NDArray],
  feedforward : Array[@vec.NDArray],
  feedback : Array[@vec.NDArray],
  alpha : Double,
  dt : Double,
  config : IlqrConfig,
) -> (Array[@vec.NDArray], Array[@vec.NDArray]) {
  let horizon = controls.length()
  let next_states = Array::make(horizon + 1, states[0])
  next_states[0] = states[0]
  let next_controls = Array::make(horizon, controls[0])
  for k in 0..<horizon {
    let deviation = @spec.vsub(next_states[k], states[k])
    let raw = @spec.vadd(
      @spec.vadd(controls[k], @spec.vscale(feedforward[k], alpha)),
      @spec.mapply(feedback[k], deviation),
    )
    let bounded = @spec.vzeros(@spec.vlen(raw))
    for i in 0..<@spec.vlen(raw) {
      @spec.vset(
        bounded,
        i,
        clamp_scalar(
          @spec.vget(raw, i),
          config.control.low,
          config.control.high,
        ),
      )
    }
    next_controls[k] = bounded
    next_states[k + 1] = model.step(next_states[k], bounded, dt)
  }
  (next_states, next_controls)
}

///|
/// `d step / d u` by a central difference, the derivative the contract does not
/// promise.
fn control_jacobian(
  model : &@spec.Model,
  x : @vec.NDArray,
  u : @vec.NDArray,
  dt : Double,
) -> @vec.NDArray {
  let m = @spec.vlen(u)
  let rows = @spec.vlen(x)
  let jacobian = @spec.mzeros(rows, m)
  for j in 0..<m {
    let bump = @spec.vzeros(m)
    @spec.vset(bump, j, @spec.jacobian_step)
    let plus = model.step(x, @spec.vadd(u, bump), dt)
    let minus = model.step(x, @spec.vsub(u, bump), dt)
    for i in 0..<rows {
      @spec.mset(
        jacobian,
        i,
        j,
        (@spec.vget(plus, i) - @spec.vget(minus, i)) /
        (2.0 * @spec.jacobian_step),
      )
    }
  }
  jacobian
}

///|
pub extend IlqrConfig with @debug.Debug::{to_repr}
