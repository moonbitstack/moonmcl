///|
/// The Rauch-Tung-Striebel smoother: the forward filter's estimates refined by a
/// backward pass over the same record.
pub fn rts(
  states~ : Array[@vec.NDArray],
  covariances~ : Array[@vec.NDArray],
  transitions~ : Array[@vec.NDArray],
  process~ : @vec.NDArray,
) -> (Array[@vec.NDArray], Array[@vec.NDArray]) raise @spec.Refused {
  let steps = states.length()
  if steps == 0 {
    raise @spec.Refused::Empty
  }
  if covariances.length() != steps {
    raise @spec.Refused::Dimension(got=covariances.length(), want=steps)
  }
  if steps > 1 && transitions.length() != steps - 1 {
    raise @spec.Refused::Dimension(got=transitions.length(), want=steps - 1)
  }
  let smoothed_states = Array::makei(steps, fn(k) { @spec.vclone(states[k]) })
  let smoothed_covariances = Array::makei(steps, fn(k) { covariances[k] })
  for k in (steps - 2)>=..0 {
    let transition = transitions[k]
    let predicted_state = @spec.mapply(transition, states[k])
    let predicted_covariance = @spec.madd(
      @spec.mmul(
        @spec.mmul(transition, covariances[k]),
        @spec.mtrans(transition),
      ),
      process,
    )
    let gain = @spec.mtrans(
      @spec.msolve(predicted_covariance, @spec.mmul(transition, covariances[k])),
    )
    smoothed_states[k] = @spec.vadd(
      states[k],
      @spec.mapply(gain, @spec.vsub(smoothed_states[k + 1], predicted_state)),
    )
    smoothed_covariances[k] = @spec.madd(
      covariances[k],
      @spec.mmul(
        @spec.mmul(
          gain,
          @spec.msub(smoothed_covariances[k + 1], predicted_covariance),
        ),
        @spec.mtrans(gain),
      ),
    )
  }
  (smoothed_states, smoothed_covariances)
}

///|
/// Online fixed-lag RTS smoother maintaining a sliding window of the most
/// recent `lag + 1` filtered estimates.
pub struct FixedLagSmoother {
  lag : Int32
  process : @vec.NDArray
  states : Array[@vec.NDArray]
  covariances : Array[@vec.NDArray]
  transitions : Array[@vec.NDArray]
}

///|
/// Creates a `FixedLagSmoother` with window lag `lag` and process noise
/// covariance `process`.
pub fn FixedLagSmoother::new(
  lag~ : Int32 = 5,
  process~ : @vec.NDArray,
) -> FixedLagSmoother {
  {
    lag: if lag < 1 {
      1
    } else {
      lag
    },
    process,
    states: [],
    covariances: [],
    transitions: [],
  }
}

///|
/// Appends one filtered `(state, covariance)` step (with optional `transition`
/// from the previous step) and returns the smoothed `(states, covariances)`
/// window over the last `<= lag + 1` steps.
pub fn FixedLagSmoother::push(
  self : FixedLagSmoother,
  state : @vec.NDArray,
  covariance : @vec.NDArray,
  transition? : @vec.NDArray,
) -> (Array[@vec.NDArray], Array[@vec.NDArray]) raise @spec.Refused {
  if self.states.length() > 0 {
    match transition {
      Some(f) => self.transitions.push(f)
      None => self.transitions.push(@spec.meye(@spec.vlen(state)))
    }
  }
  self.states.push(@spec.vclone(state))
  self.covariances.push(covariance)
  let max_len = self.lag + 1
  while self.states.length() > max_len {
    ignore(self.states.remove(0))
    ignore(self.covariances.remove(0))
    if self.transitions.length() > 0 {
      ignore(self.transitions.remove(0))
    }
  }
  rts(
    states=self.states,
    covariances=self.covariances,
    transitions=self.transitions,
    process=self.process,
  )
}
