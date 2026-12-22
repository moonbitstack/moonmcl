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
