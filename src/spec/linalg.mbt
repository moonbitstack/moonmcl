// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// One-line delegations to `@moonvec/linalg`. Zero private dense linear algebra
// decompositions live in moonmcl.

///|
/// Frobenius norm of matrix `m` (delegates to `@linalg.matrix_norm`).
pub fn mnorm(m : @vec.NDArray) -> Double {
  @linalg.matrix_norm(m) catch {
    _ => 0.0
  }
}

///|
/// Delegates dense linear solve `a x = b` to `@moonvec/linalg.solve`.
pub fn msolve(a : @vec.NDArray, b : @vec.NDArray) -> @vec.NDArray raise Refused {
  @linalg.solve(a, b) catch {
    _ => raise Refused::Singular(at=0)
  }
}

///|
/// Delegates dense linear vector solve `a x = b` to `@moonvec/linalg.solve`.
pub fn msolve_vec(
  a : @vec.NDArray,
  b : @vec.NDArray,
) -> @vec.NDArray raise Refused {
  let n = vlen(b)
  let col = mzeros(n, 1)
  mset_col(col, 0, b)
  let solved = msolve(a, col)
  mcol(solved, 0)
}

///|
/// Delegates Cholesky factorization to `@moonvec/linalg.cholesky`.
pub fn mcholesky(a : @vec.NDArray) -> @vec.NDArray raise Refused {
  @linalg.cholesky(a) catch {
    _ => raise Refused::NotPositiveDefinite(at=0)
  }
}

///|
/// Solves `L L^T x = b` given lower Cholesky factor `L` via `@moonvec/linalg.solve_triangular`.
pub fn mcholesky_solve(
  factor : @vec.NDArray,
  b : @vec.NDArray,
) -> @vec.NDArray raise Refused {
  let y = @linalg.solve_triangular(factor, b, lower=true) catch {
    _ => raise Refused::Singular(at=0)
  }
  @linalg.solve_triangular(mtrans(factor), y, lower=false) catch {
    _ => raise Refused::Singular(at=0)
  }
}

///|
/// Delegates matrix inverse to `@moonvec/linalg.inv`.
pub fn minv(a : @vec.NDArray) -> @vec.NDArray raise Refused {
  @linalg.inv(a) catch {
    _ => raise Refused::Singular(at=0)
  }
}

///|
/// Delegates matrix determinant to `@moonvec/linalg.det`.
pub fn mdet(a : @vec.NDArray) -> Double raise Refused {
  @linalg.det(a) catch {
    _ => raise Refused::Singular(at=0)
  }
}

///|
/// Delegates matrix exponential to `@moonvec/linalg.expm`.
pub fn mexpm(a : @vec.NDArray) -> @vec.NDArray raise Refused {
  @linalg.expm(a) catch {
    _ => raise Refused::Unreachable
  }
}

///|
/// Delegates QR factorization to `@moonvec/linalg.qr`.
pub fn mqr(a : @vec.NDArray) -> (@vec.NDArray, @vec.NDArray) raise Refused {
  @linalg.qr(a) catch {
    _ => raise Refused::Singular(at=0)
  }
}

///|
/// Delegates symmetric eigendecomposition to `@moonvec/linalg.eigh`.
pub fn meigh(a : @vec.NDArray) -> (@vec.NDArray, @vec.NDArray) raise Refused {
  @linalg.eigh(a) catch {
    _ => raise Refused::Unreachable
  }
}

///|
/// Delegates real Schur decomposition to `@moonvec/linalg.schur`.
pub fn mschur(a : @vec.NDArray) -> (@vec.NDArray, @vec.NDArray) raise Refused {
  @linalg.schur(a) catch {
    _ => raise Refused::Unreachable
  }
}

///|
/// Delegates continuous/discrete Lyapunov equation solve to `@moonvec/linalg.solve_lyapunov`.
pub fn msolve_lyapunov(
  a : @vec.NDArray,
  q : @vec.NDArray,
  discrete~ : Bool = false,
) -> @vec.NDArray raise Refused {
  @linalg.solve_lyapunov(a, q, discrete~) catch {
    _ => raise Refused::Unreachable
  }
}

///|
/// Delegates SVD to `@moonvec/linalg.svd`.
pub fn msvd(
  a : @vec.NDArray,
) -> (@vec.NDArray, @vec.NDArray, @vec.NDArray) raise Refused {
  @linalg.svd(a) catch {
    _ => raise Refused::Unreachable
  }
}
