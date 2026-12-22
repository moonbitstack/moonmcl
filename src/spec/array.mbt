// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Thin pure convenience helpers over `@moonvec.NDArray` (1D `[n]` vectors and
// 2D `[rows, cols]` row-major F64 matrices) plus one-line delegations to
// `@moonvec/linalg`. Zero private dense linear algebra decompositions live here.

///|
/// Allocates a zero 1D F64 `NDArray` of length `n`.
pub fn vzeros(n : Int32) -> @vec.NDArray {
  @vec.zeros([n], dtype=@vec.DType::F64) catch {
    _ => abort("vzeros failed")
  }
}

///|
/// Allocates a constant 1D F64 `NDArray` of length `n`.
pub fn vfilled(n : Int32, value : Double) -> @vec.NDArray {
  @vec.full([n], @vec.Number::Real(value), dtype=@vec.DType::F64) catch {
    _ => abort("vfilled failed")
  }
}

///|
/// Constructs a 1D F64 `NDArray` from a slice of doubles.
pub fn vof(values : ArrayView[Double]) -> @vec.NDArray {
  let arr = Array::makei(values.length(), fn(i) { values[i] })
  @vec.from_doubles(arr, [arr.length()], dtype=@vec.DType::F64) catch {
    _ => abort("vof failed")
  }
}

///|
/// Constructs a 1D F64 `NDArray` from a `FixedArray[Double]`.
pub fn vfrom_fixed(values : FixedArray[Double]) -> @vec.NDArray {
  let arr = Array::makei(values.length(), fn(i) { values[i] })
  @vec.from_doubles(arr, [arr.length()], dtype=@vec.DType::F64) catch {
    _ => abort("vfrom_fixed failed")
  }
}

///|
/// Returns `count` evenly spaced doubles across `[start, stop]`.
pub fn vlinspace(start : Double, stop : Double, count : Int32) -> @vec.NDArray {
  @vec.linspace(start~, stop~, num=count, dtype=@vec.DType::F64) catch {
    _ => abort("vlinspace failed")
  }
}

///|
/// Length of a 1D `NDArray` vector (zero allocation).
pub fn vlen(v : @vec.NDArray) -> Int32 {
  if v.ndim() > 0 {
    v.size()
  } else {
    0
  }
}

///|
/// Reads element `i` of a 1D F64 `NDArray`.
pub fn vget(v : @vec.NDArray, i : Int32) -> Double {
  if v.is_contiguous() {
    (v.buffer().read(v.offset() + i) catch { _ => abort("vget OOB") }).to_double()
  } else {
    (v.at([i]) catch { _ => abort("vget OOB") }).to_double()
  }
}

///|
/// Writes element `i` of a 1D F64 `NDArray`.
pub fn vset(v : @vec.NDArray, i : Int32, value : Double) -> Unit {
  if v.is_contiguous() {
    v.buffer().write(v.offset() + i, @vec.Number::Real(value)) catch {
      _ => abort("vset OOB")
    }
  } else {
    v.set_at([i], @vec.Number::Real(value)) catch {
      _ => abort("vset OOB")
    }
  }
}

///|
/// Clones a vector or matrix `NDArray`.
pub fn vclone(v : @vec.NDArray) -> @vec.NDArray {
  v.copy() catch {
    _ => abort("vclone failed")
  }
}

///|
/// Converts a 1D `NDArray` to `Array[Double]`.
pub fn vto_array(v : @vec.NDArray) -> Array[Double] {
  v.to_doubles() catch {
    _ => abort("vto_array failed")
  }
}

///|
/// Elementwise sum `a + b` of two 1D vectors.
pub fn vadd(a : @vec.NDArray, b : @vec.NDArray) -> @vec.NDArray {
  let n = vlen(a)
  let out = vzeros(n)
  for i in 0..<n {
    vset(out, i, vget(a, i) + vget(b, i))
  }
  out
}

///|
/// Elementwise difference `a - b` of two 1D vectors.
pub fn vsub(a : @vec.NDArray, b : @vec.NDArray) -> @vec.NDArray {
  let n = vlen(a)
  let out = vzeros(n)
  for i in 0..<n {
    vset(out, i, vget(a, i) - vget(b, i))
  }
  out
}

///|
/// Scales vector `a` by scalar `s`.
pub fn vscale(a : @vec.NDArray, s : Double) -> @vec.NDArray {
  let n = vlen(a)
  let out = vzeros(n)
  for i in 0..<n {
    vset(out, i, vget(a, i) * s)
  }
  out
}

///|
/// Computes `a + alpha * b`.
pub fn vaxpy(
  a : @vec.NDArray,
  alpha : Double,
  b : @vec.NDArray,
) -> @vec.NDArray {
  let n = vlen(a)
  let out = vzeros(n)
  for i in 0..<n {
    vset(out, i, vget(a, i) + alpha * vget(b, i))
  }
  out
}

///|
/// Negates vector `a`.
pub fn vnegate(a : @vec.NDArray) -> @vec.NDArray {
  vscale(a, -1.0)
}

///|
/// Elementwise product of two 1D vectors.
pub fn vhadamard(a : @vec.NDArray, b : @vec.NDArray) -> @vec.NDArray {
  let n = vlen(a)
  let out = vzeros(n)
  for i in 0..<n {
    vset(out, i, vget(a, i) * vget(b, i))
  }
  out
}

///|
/// Dot product of two 1D vectors.
pub fn vdot(a : @vec.NDArray, b : @vec.NDArray) -> Double {
  let n = vlen(a)
  let mut s = 0.0
  for i in 0..<n {
    s = s + vget(a, i) * vget(b, i)
  }
  s
}

///|
/// Squared Euclidean norm of a 1D vector.
pub fn vnorm_sq(a : @vec.NDArray) -> Double {
  vdot(a, a)
}

///|
/// Euclidean norm of a 1D vector.
pub fn vnorm(a : @vec.NDArray) -> Double {
  vnorm_sq(a).sqrt()
}

///|
/// Euclidean distance between two 1D vectors without intermediate heap allocations.
pub fn vdist(a : @vec.NDArray, b : @vec.NDArray) -> Double {
  let n = a.size()
  let mut s = 0.0
  if a.is_contiguous() && b.is_contiguous() {
    let ba = a.buffer()
    let bb = b.buffer()
    let oa = a.offset()
    let ob = b.offset()
    for i in 0..<n {
      let da = (ba.read(oa + i) catch { _ => abort("vdist OOB") }).to_double()
      let db = (bb.read(ob + i) catch { _ => abort("vdist OOB") }).to_double()
      let d = da - db
      s = s + d * d
    }
  } else {
    for i in 0..<n {
      let d = vget(a, i) - vget(b, i)
      s = s + d * d
    }
  }
  s.sqrt()
}

///|
/// Linear interpolation `(1 - t) * a + t * b` allocating a single output vector.
pub fn vlerp(a : @vec.NDArray, b : @vec.NDArray, t : Double) -> @vec.NDArray {
  let n = vlen(a)
  let out = vzeros(n)
  let inv = 1.0 - t
  if a.is_contiguous() && b.is_contiguous() {
    let ba = a.buffer()
    let bb = b.buffer()
    let bo = out.buffer()
    let oa = a.offset()
    let ob = b.offset()
    for i in 0..<n {
      let da = (ba.read(oa + i) catch { _ => abort("vlerp OOB") }).to_double()
      let db = (bb.read(ob + i) catch { _ => abort("vlerp OOB") }).to_double()
      bo.write(i, @vec.Number::Real(inv * da + t * db)) catch {
        _ => abort("vlerp OOB")
      }
    }
  } else {
    for i in 0..<n {
      vset(out, i, inv * vget(a, i) + t * vget(b, i))
    }
  }
  out
}

///|
/// Unit-length vector along `a` (returns zero vector when norm is zero).
pub fn vnormalized(a : @vec.NDArray) -> @vec.NDArray {
  let n = vnorm(a)
  if n <= 1.0e-15 {
    vzeros(vlen(a))
  } else {
    vscale(a, 1.0 / n)
  }
}

///|
/// Maximum absolute element of a 1D vector.
pub fn vmax_abs(a : @vec.NDArray) -> Double {
  let n = vlen(a)
  let mut best = 0.0
  for i in 0..<n {
    let v = vget(a, i).abs()
    if v > best {
      best = v
    }
  }
  best
}

///|
/// Sum of elements of a 1D vector.
pub fn vsum(a : @vec.NDArray) -> Double {
  let n = vlen(a)
  let mut s = 0.0
  for i in 0..<n {
    s = s + vget(a, i)
  }
  s
}

///|
/// Elementwise approximate equality for 1D vectors.
pub fn vapprox(
  a : @vec.NDArray,
  b : @vec.NDArray,
  tolerance~ : Double = 1.0e-9,
) -> Bool {
  let n = vlen(a)
  if vlen(b) != n {
    return false
  }
  for i in 0..<n {
    if (vget(a, i) - vget(b, i)).abs() > tolerance {
      return false
    }
  }
  true
}

///|
/// True when every element of `a` is finite.
pub fn vis_finite(a : @vec.NDArray) -> Bool {
  for x in vto_array(a) {
    if x.is_nan() || x.is_inf() {
      return false
    }
  }
  true
}

///|
/// Allocates a zero `[rows, cols]` F64 `NDArray`.
pub fn mzeros(rows : Int32, cols : Int32) -> @vec.NDArray {
  @vec.zeros([rows, cols], dtype=@vec.DType::F64) catch {
    _ => abort("mzeros failed")
  }
}

///|
/// Allocates a constant `[rows, cols]` F64 `NDArray`.
pub fn mfilled(rows : Int32, cols : Int32, value : Double) -> @vec.NDArray {
  @vec.full([rows, cols], @vec.Number::Real(value), dtype=@vec.DType::F64) catch {
    _ => abort("mfilled failed")
  }
}

///|
/// Allocates an `n x n` identity F64 `NDArray`.
pub fn meye(n : Int32) -> @vec.NDArray {
  @vec.eye(n~, dtype=@vec.DType::F64) catch {
    _ => abort("meye failed")
  }
}

///|
/// Constructs a 2D F64 `NDArray` from row slices.
pub fn mof(rows : Array[Array[Double]]) -> @vec.NDArray {
  @vec.matrix(rows, dtype=@vec.DType::F64) catch {
    _ => abort("mof failed")
  }
}

///|
/// Constructs a 2D F64 `NDArray` from a flat row-major `FixedArray[Double]`.
pub fn mfrom_fixed(
  rows : Int32,
  cols : Int32,
  data : FixedArray[Double],
) -> @vec.NDArray {
  let arr = Array::makei(data.length(), fn(i) { data[i] })
  @vec.from_doubles(arr, [rows, cols], dtype=@vec.DType::F64) catch {
    _ => abort("mfrom_fixed failed")
  }
}

///|
/// Number of rows of a 2D `NDArray`.
pub fn mrows(m : @vec.NDArray) -> Int32 {
  let s = m.shape()
  if s.length() > 0 {
    s[0]
  } else {
    0
  }
}

///|
/// Number of columns of a 2D `NDArray`.
pub fn mcols(m : @vec.NDArray) -> Int32 {
  let s = m.shape()
  if s.length() > 1 {
    s[1]
  } else {
    1
  }
}

///|
/// Reads entry `(r, c)` of a 2D F64 `NDArray`.
pub fn mget(m : @vec.NDArray, r : Int32, c : Int32) -> Double {
  if m.is_contiguous() {
    let cols = mcols(m)
    (m.buffer().read(m.offset() + r * cols + c) catch {
      _ => abort("mget OOB")
    }).to_double()
  } else {
    (m.at([r, c]) catch { _ => abort("mget OOB") }).to_double()
  }
}

///|
/// Writes entry `(r, c)` of a 2D F64 `NDArray`.
pub fn mset(m : @vec.NDArray, r : Int32, c : Int32, value : Double) -> Unit {
  if m.is_contiguous() {
    let cols = mcols(m)
    m.buffer().write(m.offset() + r * cols + c, @vec.Number::Real(value)) catch {
      _ => abort("mset OOB")
    }
  } else {
    m.set_at([r, c], @vec.Number::Real(value)) catch {
      _ => abort("mset OOB")
    }
  }
}

///|
/// Adds `delta` in place to entry `(r, c)`.
pub fn madd_to(m : @vec.NDArray, r : Int32, c : Int32, delta : Double) -> Unit {
  mset(m, r, c, mget(m, r, c) + delta)
}

///|
/// Elementwise sum `a + b` of two 2D matrices.
pub fn madd(a : @vec.NDArray, b : @vec.NDArray) -> @vec.NDArray {
  let r = mrows(a)
  let c = mcols(a)
  let out = mzeros(r, c)
  for i in 0..<r {
    for j in 0..<c {
      mset(out, i, j, mget(a, i, j) + mget(b, i, j))
    }
  }
  out
}

///|
/// Elementwise difference `a - b` of two 2D matrices.
pub fn msub(a : @vec.NDArray, b : @vec.NDArray) -> @vec.NDArray {
  let r = mrows(a)
  let c = mcols(a)
  let out = mzeros(r, c)
  for i in 0..<r {
    for j in 0..<c {
      mset(out, i, j, mget(a, i, j) - mget(b, i, j))
    }
  }
  out
}

///|
/// Scales matrix `a` by scalar `s`.
pub fn mscale(a : @vec.NDArray, s : Double) -> @vec.NDArray {
  let r = mrows(a)
  let c = mcols(a)
  let out = mzeros(r, c)
  for i in 0..<r {
    for j in 0..<c {
      mset(out, i, j, mget(a, i, j) * s)
    }
  }
  out
}

///|
/// Negates matrix `a`.
pub fn mnegate(a : @vec.NDArray) -> @vec.NDArray {
  mscale(a, -1.0)
}

///|
/// Matrix product `a * b` (delegates to `@vec.matmul`).
pub fn mmul(a : @vec.NDArray, b : @vec.NDArray) -> @vec.NDArray {
  @vec.matmul(a, b) catch {
    _ => abort("mmul shape mismatch")
  }
}

///|
/// Matrix transpose `a^T`.
pub fn mtrans(a : @vec.NDArray) -> @vec.NDArray {
  let r = mrows(a)
  let c = mcols(a)
  let out = mzeros(c, r)
  for i in 0..<r {
    for j in 0..<c {
      mset(out, j, i, mget(a, i, j))
    }
  }
  out
}

///|
/// Matrix-vector product `a * x`.
pub fn mapply(a : @vec.NDArray, x : @vec.NDArray) -> @vec.NDArray {
  let r = mrows(a)
  let c = mcols(a)
  let out = vzeros(r)
  for i in 0..<r {
    let mut s = 0.0
    for j in 0..<c {
      s = s + mget(a, i, j) * vget(x, j)
    }
    vset(out, i, s)
  }
  out
}

///|
/// Transposed matrix-vector product `a^T * x`.
pub fn mapply_t(a : @vec.NDArray, x : @vec.NDArray) -> @vec.NDArray {
  let r = mrows(a)
  let c = mcols(a)
  let out = vzeros(c)
  for j in 0..<c {
    let mut s = 0.0
    for i in 0..<r {
      s = s + mget(a, i, j) * vget(x, i)
    }
    vset(out, j, s)
  }
  out
}

///|
/// Extracts column `c` as a 1D vector.
pub fn mcol(m : @vec.NDArray, c : Int32) -> @vec.NDArray {
  let r = mrows(m)
  let out = vzeros(r)
  for i in 0..<r {
    vset(out, i, mget(m, i, c))
  }
  out
}

///|
/// Extracts row `r` as a 1D vector.
pub fn mrow(m : @vec.NDArray, r : Int32) -> @vec.NDArray {
  let c = mcols(m)
  let out = vzeros(c)
  for j in 0..<c {
    vset(out, j, mget(m, r, j))
  }
  out
}

///|
/// Overwrites column `c` with vector `v`.
pub fn mset_col(m : @vec.NDArray, c : Int32, v : @vec.NDArray) -> Unit {
  let r = mrows(m)
  for i in 0..<r {
    mset(m, i, c, vget(v, i))
  }
}

///|
/// Overwrites row `r` with vector `v`.
pub fn mset_row(m : @vec.NDArray, r : Int32, v : @vec.NDArray) -> Unit {
  let c = mcols(m)
  for j in 0..<c {
    mset(m, r, j, vget(v, j))
  }
}

///|
/// Builds a diagonal matrix from 1D vector `d`.
pub fn mdiag(d : @vec.NDArray) -> @vec.NDArray {
  let n = vlen(d)
  let out = mzeros(n, n)
  for i in 0..<n {
    mset(out, i, i, vget(d, i))
  }
  out
}

///|
/// Extracts a `[height, width]` submatrix starting at `(row, col)`.
pub fn mblock(
  m : @vec.NDArray,
  row~ : Int32,
  col~ : Int32,
  height~ : Int32,
  width~ : Int32,
) -> @vec.NDArray {
  let out = mzeros(height, width)
  for i in 0..<height {
    for j in 0..<width {
      mset(out, i, j, mget(m, row + i, col + j))
    }
  }
  out
}

///|
/// Horizontally concatenates matrices `[a, b]`.
pub fn maugment(a : @vec.NDArray, b : @vec.NDArray) -> @vec.NDArray {
  let r = mrows(a)
  let ca = mcols(a)
  let cb = mcols(b)
  let out = mzeros(r, ca + cb)
  for i in 0..<r {
    for j in 0..<ca {
      mset(out, i, j, mget(a, i, j))
    }
    for j in 0..<cb {
      mset(out, i, ca + j, mget(b, i, j))
    }
  }
  out
}

///|
/// Vertically stacks matrices `[a; b]`.
pub fn mstack(a : @vec.NDArray, b : @vec.NDArray) -> @vec.NDArray {
  let ra = mrows(a)
  let rb = mrows(b)
  let c = mcols(a)
  let out = mzeros(ra + rb, c)
  for i in 0..<ra {
    for j in 0..<c {
      mset(out, i, j, mget(a, i, j))
    }
  }
  for i in 0..<rb {
    for j in 0..<c {
      mset(out, ra + i, j, mget(b, i, j))
    }
  }
  out
}

///|
/// Matrix trace (sum of main diagonal).
pub fn mtrace(m : @vec.NDArray) -> Double {
  let n = if mrows(m) < mcols(m) { mrows(m) } else { mcols(m) }
  let mut s = 0.0
  for i in 0..<n {
    s = s + mget(m, i, i)
  }
  s
}

///|
/// Frobenius norm of matrix `m` (delegates to `@linalg.matrix_norm`).
pub fn mnorm(m : @vec.NDArray) -> Double {
  @linalg.matrix_norm(m) catch {
    _ => 0.0
  }
}

///|
/// Elementwise approximate equality for 2D matrices.
pub fn mapprox(
  a : @vec.NDArray,
  b : @vec.NDArray,
  tolerance~ : Double = 1.0e-9,
) -> Bool {
  let r = mrows(a)
  let c = mcols(a)
  if mrows(b) != r || mcols(b) != c {
    return false
  }
  for i in 0..<r {
    for j in 0..<c {
      if (mget(a, i, j) - mget(b, i, j)).abs() > tolerance {
        return false
      }
    }
  }
  true
}

///|
/// Converts a 2D matrix into `Array[Array[Double]]` rows.
pub fn mto_rows(m : @vec.NDArray) -> Array[Array[Double]] {
  let r = mrows(m)
  let c = mcols(m)
  Array::makei(r, fn(i) { Array::makei(c, fn(j) { mget(m, i, j) }) })
}

///|
/// True when every element of matrix `m` is finite.
pub fn mis_finite(m : @vec.NDArray) -> Bool {
  vis_finite(m)
}

///|
/// Formats a 1D vector as a bracketed string.
pub fn vto_string(v : @vec.NDArray) -> String {
  let arr = vto_array(v)
  let sb = StringBuilder()
  sb.write_string("[")
  for i in 0..<arr.length() {
    if i > 0 {
      sb.write_string(", ")
    }
    sb.write_string(arr[i].to_string())
  }
  sb.write_string("]")
  sb.to_string()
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
