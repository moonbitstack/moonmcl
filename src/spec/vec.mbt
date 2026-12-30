// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Thin pure 1D vector helpers over `@moonvec.NDArray`.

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
