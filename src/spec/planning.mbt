///|
/// How many points the default `Validity::motion` checks between two states.
pub let motion_samples : Int32 = 16

///|
/// A state space a planner can search: where to draw random states, how far
/// apart two are, and how to walk between them.
pub(open) trait Space {
  ///|
  /// A state drawn from the space's own bounds, using `rng`.
  fn sample(Self, rng : &@rand.Rng) -> @vec.NDArray

  ///|
  /// The distance between two states, in the space's own metric.
  fn distance(Self, a : @vec.NDArray, b : @vec.NDArray) -> Double

  ///|
  /// The state `t` of the way from `a` to `b`, with `t` in `[0, 1]`.
  fn interpolate(Self, a : @vec.NDArray, b : @vec.NDArray, t : Double) -> @vec.NDArray
}

///|
/// Which states and motions a motion planner may use.
pub(open) trait Validity {
  ///|
  /// Whether the state `x` is free.
  fn valid(Self, x : @vec.NDArray) -> Bool

  ///|
  /// Whether the motion from `a` to `b` stays free.
  fn motion(Self, space : &Space, a : @vec.NDArray, b : @vec.NDArray) -> Bool = _
}

///|
/// The default motion check: every point of the interpolation is valid.
impl Validity with fn motion(self, space, a, b) {
  for i in 0..<=motion_samples {
    let t = i.to_double() / motion_samples.to_double()
    if !self.valid(space.interpolate(a, b, t)) {
      return false
    }
  }
  true
}

///|
/// How long a planner may search.
#derive(Debug)
pub(all) struct Budget {
  /// The number of samples or iterations to draw before giving up.
  iterations : Int32
  /// A wall-clock limit in seconds, when the caller has a clock.
  seconds : Double?
}

///|
/// The default budget: `iterations` samples and no wall-clock limit.
pub let budget : Budget = { iterations: 2000, seconds: None, }

///|
/// A planner: a start, a goal and a budget, out comes a path of states.
pub(open) trait Planner {
  ///|
  /// The path, including both ends, or `Refused::Exceeded` / `Refused::Unreachable`.
  fn plan(Self, start : @vec.NDArray, goal : @vec.NDArray, budget : Budget) -> Array[
    @vec.NDArray,
  ] raise Refused
}

///|
pub extend Budget with @debug.Debug::{to_repr}
