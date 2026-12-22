// The safety filter. A nominal controller is the one that is allowed to be fast
// and optimistic; this stage only ever moves its command towards the safe side,
// and by as little as it can.

///|
/// The knobs of the control-barrier-function filter.
///
/// `iterations` bounds the alternating projection. The filter is exact when it
/// converges, and the bound is there so a pathological gradient cannot stall a
/// control period.
#derive(Debug)
pub(all) struct CbfConfig {
  iterations : Int32
  tolerance : Double
}

///|
/// The preset the barrier filter runs with.
pub let cbf_config : CbfConfig = { iterations: 64, tolerance: 1.0e-9, }

///|
/// The safe input closest to the nominal one.
///
/// The barrier `h` is the one the caller computed for the current state;
/// `gradient` is `d h / d u`, `drift` is `d h / d t` without the input, and
/// `alpha` is the class-K gain that decides how hard the filter pushes towards a
/// larger barrier. The result satisfies
/// `drift + gradient * u + alpha * barrier >= 0` inside the box, or the closest
/// point to that set when the box and the half-space do not meet.
///
/// Dykstra's alternating projection rather than plain alternation: plain
/// alternation lands on a point of the intersection but not on the nearest one,
/// and the whole point of a safety filter is to change the command as little as
/// possible.
pub fn cbf_filter(
  nominal~ : @vec.NDArray,
  gradient~ : @vec.NDArray,
  drift~ : Double,
  barrier~ : Double,
  alpha~ : Double,
  lower~ : @vec.NDArray,
  upper~ : @vec.NDArray,
  config~ : CbfConfig = cbf_config,
) -> @vec.NDArray {
  let n = @spec.vlen(nominal)
  let mut x = @spec.vclone(nominal)
  let mut correction_box = @spec.vzeros(n)
  let mut correction_half = @spec.vzeros(n)
  let offset = drift + alpha * barrier
  let norm_squared = @spec.vdot(gradient, gradient)
  for _ in 0..<config.iterations {
    let with_box = @spec.vadd(x, correction_box)
    let boxed = @spec.vzeros(n)
    for i in 0..<n {
      @spec.vset(
        boxed,
        i,
        clamp_scalar(
          @spec.vget(with_box, i),
          @spec.vget(lower, i),
          @spec.vget(upper, i),
        ),
      )
    }
    correction_box = @spec.vsub(with_box, boxed)
    let with_half = @spec.vadd(boxed, correction_half)
    let mut safe = @spec.vclone(with_half)
    if norm_squared > 0.0 {
      let slack = @spec.vdot(gradient, with_half) + offset
      if slack < 0.0 {
        safe = @spec.vaxpy(with_half, -slack / norm_squared, gradient)
      }
    }
    correction_half = @spec.vsub(with_half, safe)
    let shift = @spec.vmax_abs(@spec.vsub(safe, x))
    x = safe
    if shift <= config.tolerance {
      break
    }
  }
  x
}

///|
pub extend CbfConfig with @debug.Debug::{to_repr}
