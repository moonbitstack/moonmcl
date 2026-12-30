// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Thin pure 2D row-major F64 matrix helpers over `@moonvec.NDArray`.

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
