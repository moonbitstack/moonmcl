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
pub extend Riccati with @debug.Debug::{to_repr}
