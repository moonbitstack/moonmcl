// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Three-layer configuration merging (`Preset < Config < Flat`) via `@moonknob`.

///|
/// Shared solver and numerical tolerances across `moonmcl` algorithms.
#derive(Eq, @debug.Debug)
pub(all) struct MclConfig {
  /// Default stopping tolerance for iterative solvers.
  tol : Double
  /// Default maximum iteration count for iterative solvers.
  max_iter : Int32
  /// Finite-difference perturbation step size.
  fd_step : Double
  /// Regularization damping added to near-singular normal equations.
  damping : Double
}

///|
/// Default `MclConfig` preset for double-precision deterministic control.
pub fn MclConfig::default() -> MclConfig {
  { tol: 1.0e-8, max_iter: 200, fd_step: 1.0e-6, damping: 1.0e-9, }
}

///|
/// Resolves `MclConfig` using `@moonknob.Merge` (`Preset < Config < Flat`).
#callsite(autofill(loc))
pub fn MclConfig::resolve(
  base? : MclConfig,
  tol? : Double,
  max_iter? : Int32,
  fd_step? : Double,
  damping? : Double,
  wins~ : @knob.Wins = @knob.Wins::Extra,
  clash~ : @knob.OnClash[MclConfig] = @knob.OnClash::Ignore,
  loc~ : SourceLoc,
) -> MclConfig {
  let preset = MclConfig::default()
  let seed = match base {
    Some(b) => b
    None => preset
  }
  let m = @knob.Merge::new(wins)
  let merged = {
    tol: m.pick("tol", seed.tol, tol),
    max_iter: m.pick("max_iter", seed.max_iter, max_iter),
    fd_step: m.pick("fd_step", seed.fd_step, fd_step),
    damping: m.pick("damping", seed.damping, damping),
  }
  m.settle(clash, seed, merged, "MclConfig", loc~)
}
