// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Unified error taxonomy for moonmcl: every refusal reports a typed variant so
// callers can branch cleanly without parsing strings.

///|
/// A refusal: the input was not acceptable, or a computation could not reach a
/// result.
pub(all) suberror Refused {
  /// A vector or matrix has `got` entries where the operation needs `want`.
  Dimension(got~ : Int32, want~ : Int32)
  /// An operation that needs at least one entry was handed an empty operand.
  Empty
  /// A pivot vanished at column `at`, so the matrix has no inverse.
  Singular(at~ : Int32)
  /// A Cholesky pivot at column `at` was not positive definite.
  NotPositiveDefinite(at~ : Int32)
  /// A gain of `got` is outside the range the algorithm allows.
  Gain(got~ : Double)
  /// A value of `got` is outside the inclusive band `[low, high]`.
  Range(got~ : Double, low~ : Double, high~ : Double)
  /// An iteration stopped at `limit` steps with `got` steps still to go.
  Exceeded(limit~ : Int32, got~ : Int32)
  /// No exact solution exists for the requested pose or boundary condition.
  Unreachable
}
