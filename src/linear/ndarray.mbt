// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

///|
/// Convert this `Vec` to a 1-D `@moonvec.NDArray` of dtype `Float64`.
pub fn Vec::to_ndarray(self : Vec) -> @moonvec.NDArray raise Refused {
  let vals = Array::makei(self.len(), fn(i) { self.data[i] })
  @moonvec.array(vals, dtype=@moonvec.F64) catch {
    _ => raise Refused::Unreachable
  }
}

///|
/// Construct a `Vec` from a 1-D `@moonvec.NDArray`.
pub fn Vec::from_ndarray(arr : @moonvec.NDArray) -> Vec raise Refused {
  let shape = arr.shape()
  if shape.length() != 1 {
    raise Refused::Dimension(got=shape.length(), want=1)
  }
  let vals = arr.to_doubles() catch { _ => raise Refused::Unreachable }
  Vec::of(vals)
}

///|
/// Convert this `Mat` to a 2-D `@moonvec.NDArray` of shape `[rows, cols]`.
pub fn Mat::to_ndarray(self : Mat) -> @moonvec.NDArray raise Refused {
  let n = self.rows * self.cols
  let vals = Array::makei(n, fn(i) { self.data[i] })
  let flat = @moonvec.array(vals, dtype=@moonvec.F64) catch {
    _ => raise Refused::Unreachable
  }
  @moonvec.reshape(flat, [self.rows, self.cols]) catch {
    _ => raise Refused::Unreachable
  }
}

///|
/// Construct a `Mat` from a 2-D `@moonvec.NDArray`.
pub fn Mat::from_ndarray(arr : @moonvec.NDArray) -> Mat raise Refused {
  let shape = arr.shape()
  if shape.length() != 2 {
    raise Refused::Dimension(got=shape.length(), want=2)
  }
  let rows = shape[0]
  let cols = shape[1]
  let vals = arr.to_doubles() catch { _ => raise Refused::Unreachable }
  Mat::from_fixed(rows, cols, FixedArray::from_array(vals[:]))
}
