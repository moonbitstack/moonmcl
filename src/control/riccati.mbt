///|
/// The solution of a discrete algebraic Riccati equation: the stabilising gain
/// and the cost-to-go matrix it came with.
#derive(Debug)
pub(all) struct Riccati {
  gain : @vec.NDArray
  cost : @vec.NDArray
}

///|
/// Solve the discrete algebraic Riccati equation for `(a, b)` at the weights
/// `(q, r)` by iterating the Riccati recursion to a fixed point.
///
/// The recursion is monotone from `p = q`, so it converges to the stabilising
/// solution without a Schur decomposition. A system that cannot be stabilised
/// does not converge, and the iteration says so with `Refused::Exceeded` rather
/// than returning a gain that would drive it further away.
pub fn dare(
  a~ : @vec.NDArray,
  b~ : @vec.NDArray,
  q~ : @vec.NDArray,
  r~ : @vec.NDArray,
  iterations~ : Int32 = 2000,
  tolerance~ : Double = 1.0e-10,
) -> Riccati raise @spec.Refused {
  let n = @spec.mrows(a)
  if @spec.mrows(a) != @spec.mcols(a) {
    raise @spec.Refused::Dimension(got=@spec.mcols(a), want=@spec.mrows(a))
  }
  if @spec.mrows(b) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(b), want=n)
  }
  if @spec.mrows(q) != n || @spec.mcols(q) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(q), want=n)
  }
  let m = @spec.mcols(b)
  if @spec.mrows(r) != m || @spec.mcols(r) != m {
    raise @spec.Refused::Dimension(got=@spec.mrows(r), want=m)
  }
  let at = @spec.mtrans(a)
  let bt = @spec.mtrans(b)
  let mut p = @spec.vclone(q)
  let mut gain = @spec.mzeros(m, n)
  for step in 0..<iterations {
    let btp = @spec.mmul(bt, p)
    let s = @spec.madd(r, @spec.mmul(btp, b))
    let bpa = @spec.mmul(btp, a)
    let k = @spec.msolve(s, bpa)
    let next = @spec.msub(
      @spec.madd(q, @spec.mmul(@spec.mmul(at, p), a)),
      @spec.mmul(@spec.mtrans(bpa), k),
    )
    let mut delta = 0.0
    let mut scale = 1.0
    for i in 0..<n {
      for j in 0..<n {
        let d = (@spec.mget(next, i, j) - @spec.mget(p, i, j)).abs()
        if d > delta {
          delta = d
        }
        let aij = @spec.mget(next, i, j).abs()
        if aij > scale {
          scale = aij
        }
      }
    }
    p = next
    gain = k
    if delta <= tolerance * scale {
      return { gain, cost: p, }
    }
    ignore(step)
  }
  raise @spec.Refused::Exceeded(limit=iterations, got=iterations)
}

///|
/// Solves the continuous algebraic Riccati equation
/// `A^T P + P A - P B R^{-1} B^T P + Q = 0` using the Kleinman-Newton method
/// (via `@moonvec/linalg.solve_lyapunov`) with an initial stabilising gain
/// `k0` (or `0` when `A` is already Hurwitz).
pub fn care(
  a~ : @vec.NDArray,
  b~ : @vec.NDArray,
  q~ : @vec.NDArray,
  r~ : @vec.NDArray,
  initial_gain? : @vec.NDArray,
  iterations~ : Int32 = 60,
  tolerance~ : Double = 1.0e-10,
) -> Riccati raise @spec.Refused {
  let n = @spec.mrows(a)
  if @spec.mrows(a) != @spec.mcols(a) {
    raise @spec.Refused::Dimension(got=@spec.mcols(a), want=@spec.mrows(a))
  }
  if @spec.mrows(b) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(b), want=n)
  }
  if @spec.mrows(q) != n || @spec.mcols(q) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(q), want=n)
  }
  let m = @spec.mcols(b)
  if @spec.mrows(r) != m || @spec.mcols(r) != m {
    raise @spec.Refused::Dimension(got=@spec.mrows(r), want=m)
  }
  let r_inv = @spec.minv(r)
  let bt = @spec.mtrans(b)
  let mut k = match initial_gain {
    Some(g) => @spec.vclone(g)
    None => @spec.mzeros(m, n)
  }
  let mut p = @spec.vclone(q)
  for _ in 0..<iterations {
    let a_cl = @spec.msub(a, @spec.mmul(b, k))
    let q_cl = @spec.madd(q, @spec.mmul(@spec.mmul(@spec.mtrans(k), r), k))
    // solve_lyapunov solves A X + X A^T = -Q; pass A_cl^T so A_cl^T P + P A_cl = -Q_cl
    let next_p = @spec.msolve_lyapunov(
      @spec.mtrans(a_cl),
      @spec.mscale(q_cl, -1.0),
      discrete=false,
    )
    let sym_p = @spec.mscale(@spec.madd(next_p, @spec.mtrans(next_p)), 0.5)
    let next_k = @spec.mmul(@spec.mmul(r_inv, bt), sym_p)
    let mut delta = 0.0
    let mut scale = 1.0
    for i in 0..<n {
      for j in 0..<n {
        let d = (@spec.mget(sym_p, i, j) - @spec.mget(p, i, j)).abs()
        if d > delta {
          delta = d
        }
        let v = @spec.mget(sym_p, i, j).abs()
        if v > scale {
          scale = v
        }
      }
    }
    p = sym_p
    k = next_k
    if delta <= tolerance * scale {
      return { gain: k, cost: p, }
    }
  }
  raise @spec.Refused::Exceeded(limit=iterations, got=iterations)
}

///|
pub extend Riccati with @debug.Debug::{to_repr}
