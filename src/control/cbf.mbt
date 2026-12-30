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
/// A single linearised control barrier constraint `gradient^T u + drift + alpha * barrier >= 0`.
#derive(Debug)
pub(all) struct CbfConstraint {
  /// Gradient `dh / du` (or Lie derivative `L_g h`).
  gradient : @vec.NDArray
  /// Drift term `L_f h`.
  drift : Double
  /// Current barrier value `h(x)`.
  barrier : Double
  /// Class-K gain `alpha > 0`.
  alpha : Double
}

///|
/// Multi-obstacle HOCBF-CLF-QP safety filter backed by `@moonopt/qp`.
///
/// Minimises `||u - nominal||^2 + slack_weight * delta^2` subject to
/// `lower <= u <= upper`, every CBF constraint
/// `c.gradient^T u + c.drift + c.alpha * c.barrier >= 0`, and optional CLF
/// stability constraint `clf_grad^T u + clf_drift + clf_rate * clf_value <= delta`.
pub fn hocbf_clf_filter(
  nominal~ : @vec.NDArray,
  constraints~ : Array[CbfConstraint],
  lower~ : @vec.NDArray,
  upper~ : @vec.NDArray,
  clf_grad? : @vec.NDArray,
  clf_drift~ : Double = 0.0,
  clf_value~ : Double = 0.0,
  clf_rate~ : Double = 1.0,
  slack_weight~ : Double = 100.0,
  config~ : CbfConfig = cbf_config,
) -> @vec.NDArray raise @spec.Refused {
  let nu = @spec.vlen(nominal)
  if nu <= 0 {
    raise @spec.Refused::Empty
  }
  let has_clf = match clf_grad {
    Some(_) => true
    None => false
  }
  let n = if has_clf { nu + 1 } else { nu }
  let m = 2 * nu + constraints.length() + (if has_clf { 1 } else { 0 })
  let p = Array::makei(n, fn(_) { Array::make(n, 0.0) })
  let q = Array::make(n, 0.0)
  for i in 0..<nu {
    p[i][i] = 2.0
    q[i] = -2.0 * @spec.vget(nominal, i)
  }
  if has_clf {
    p[nu][nu] = 2.0 * slack_weight
  }
  let a = Array::makei(m, fn(_) { Array::make(n, 0.0) })
  let lo = Array::make(m, -1.0e30)
  let hi = Array::make(m, 0.0)
  let mut row = 0
  for i in 0..<nu {
    a[row][i] = 1.0
    hi[row] = @spec.vget(upper, i)
    row = row + 1
  }
  for i in 0..<nu {
    a[row][i] = -1.0
    hi[row] = -@spec.vget(lower, i)
    row = row + 1
  }
  for c in constraints {
    for i in 0..<nu {
      a[row][i] = -@spec.vget(c.gradient, i)
    }
    hi[row] = c.drift + c.alpha * c.barrier
    row = row + 1
  }
  match clf_grad {
    Some(g) => {
      for i in 0..<nu {
        a[row][i] = @spec.vget(g, i)
      }
      a[row][nu] = -1.0
      hi[row] = -(clf_drift + clf_rate * clf_value)
      row = row + 1
    }
    None => ()
  }
  let res = @qp.solve_qp_prox(
    p,
    q,
    a,
    lo,
    hi,
    tol=config.tolerance,
    max_iter=if config.iterations < 200 { 400 } else { config.iterations },
  )
  let out = @spec.vzeros(nu)
  for i in 0..<nu {
    @spec.vset(out, i, res.x[i])
  }
  out
}

///|
/// Builds a relative-degree-2 high-order control barrier constraint (HOCBF)
/// for `h_ddot = lg_h * u + lf2_h` with class-K gains `alpha1, alpha2 > 0`:
/// `lg_h^T u + lf2_h + (alpha1 + alpha2) * h_dot + alpha1 * alpha2 * h >= 0`.
pub fn hocbf_constraint_rd2(
  lg_h~ : @vec.NDArray,
  lf2_h~ : Double,
  h~ : Double,
  h_dot~ : Double,
  alpha1~ : Double = 1.0,
  alpha2~ : Double = 1.0,
) -> CbfConstraint {
  {
    gradient: lg_h,
    drift: lf2_h + (alpha1 + alpha2) * h_dot,
    barrier: h,
    alpha: alpha1 * alpha2,
  }
}

///|
pub extend CbfConfig with @debug.Debug::{to_repr}

///|
pub extend CbfConstraint with @debug.Debug::{to_repr}
