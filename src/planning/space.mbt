// Space trait implementation and turn-sign lookup for `Dubins`.

///|
/// Which way piece `index` of a word turns: `1` left, `-1` right, `0` straight.
fn piece_of(word : DubinsWord, index : Int32) -> Double {
  match word {
    Lsl => if index == 1 { 0.0 } else { 1.0 }
    Lsr => if index == 1 { 0.0 } else if index == 0 { 1.0 } else { -1.0 }
    Rsl => if index == 1 { 0.0 } else if index == 0 { -1.0 } else { 1.0 }
    Rsr => if index == 1 { 0.0 } else { -1.0 }
    Rlr => if index == 1 { 1.0 } else { -1.0 }
    Lrl => if index == 1 { -1.0 } else { 1.0 }
  }
}

///|
pub impl @spec.Space for Dubins with fn sample(self, rng) {
  let x = (@rand.random(rng) * 2.0 - 1.0) * self.extent
  let y = (@rand.random(rng) * 2.0 - 1.0) * self.extent
  let heading = @rand.random(rng) * full_turn - half_turn
  @spec.vof([x, y, heading])
}

///|
pub impl @spec.Space for Dubins with fn distance(self, a, b) {
  self.path(start=a, goal=b).length catch {
    _ => {
      let dx = @spec.vget(b, 0) - @spec.vget(a, 0)
      let dy = @spec.vget(b, 1) - @spec.vget(a, 1)
      (dx * dx + dy * dy).sqrt()
    }
  }
}

///|
pub impl @spec.Space for Dubins with fn interpolate(self, a, b, t) {
  try {
    let path = self.path(start=a, goal=b)
    path.at(path.length * t)
  } catch {
    _ =>
      @spec.vof([
        @spec.vget(a, 0) + t * (@spec.vget(b, 0) - @spec.vget(a, 0)),
        @spec.vget(a, 1) + t * (@spec.vget(b, 1) - @spec.vget(a, 1)),
        @spec.vget(a, 2) + t * (@spec.vget(b, 2) - @spec.vget(a, 2)),
      ])
  }
}

///|
pub extend Dubins with @spec.Space::{sample, distance, interpolate}

///|
pub extend DubinsWord with @debug.Debug::{to_repr}

///|
pub extend DubinsPath with @debug.Debug::{to_repr}

///|
pub extend Dubins with @debug.Debug::{to_repr}
