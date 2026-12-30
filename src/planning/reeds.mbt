// The Reeds-Shepp car space and continuous-curvature Clothoid spiral.

///|
/// One straight or curved piece of a Reeds-Shepp path.
#derive(Debug)
pub(all) struct ReedsSheppSegment {
  /// `1` for a left arc, `-1` for a right one, `0` for a straight.
  turn : Double
  /// `1` when the car drives forward along the piece, `-1` when it backs up.
  forward : Double
  /// The length of the piece, in metres.
  length : Double
}

///|
/// A Reeds-Shepp path: the word it spells, its pieces, and the pose it starts
/// from.
#derive(Debug)
pub(all) struct ReedsSheppPath {
  /// The word the path spells.
  word : ReedsSheppWord
  /// The pieces, in the order the car drives them.
  segments : Array[ReedsSheppSegment]
  /// The total length, in metres.
  length : Double
  origin : @vec.NDArray
  radius : Double
}

///|
/// A Reeds-Shepp car.
#derive(Debug)
pub(all) struct ReedsShepp {
  turning_radius : Double
  extent : Double
}

///|
/// A Reeds-Shepp car with the given radius. `extent` is the half width of the box
/// the space samples from.
pub fn ReedsShepp::new(
  turning_radius~ : Double,
  extent~ : Double = 1.0,
) -> ReedsShepp raise @spec.Refused {
  if turning_radius <= 0.0 {
    raise @spec.Refused::Gain(got=turning_radius)
  }
  if extent <= 0.0 {
    raise @spec.Refused::Gain(got=extent)
  }
  { turning_radius, extent, }
}

///|
/// The pieces of a path, from the parameters the formulas returned.
fn rs_build(
  word : ReedsSheppWord,
  params : (Double, Double, Double),
  radius : Double,
) -> Array[ReedsSheppSegment] {
  let code = word.code()
  let family = code / 4
  let (t, u, v) = params
  let halves = rs_half_turn / 2.0
  let layout = rs_layout(family)
  let shape = rs_shape(code)
  let segments : Array[ReedsSheppSegment] = []
  for i in 0..<layout.length() {
    let length = match layout[i] {
      0 => t
      1 => u
      2 => v
      _ => halves
    }
    let (turn, forward) = shape[i]
    segments.push(ReedsSheppSegment::{ turn, forward, length: length * radius, })
  }
  segments
}

///|
/// The pose at `distance` travelled along the path.
pub fn ReedsSheppPath::at(
  self : ReedsSheppPath,
  distance : Double,
) -> @vec.NDArray {
  let mut remaining = distance
  let mut x = @spec.vget(self.origin, 0)
  let mut y = @spec.vget(self.origin, 1)
  let mut heading = @spec.vget(self.origin, 2)
  for i in 0..<self.segments.length() {
    let piece = self.segments[i]
    let travelled = if remaining > piece.length {
      piece.length
    } else {
      remaining
    }
    if piece.turn == 0.0 {
      let step = travelled * piece.forward
      x = x + step * @math.cos(heading)
      y = y + step * @math.sin(heading)
    } else {
      let signed_radius = self.radius * piece.turn
      let cx = x - signed_radius * @math.sin(heading)
      let cy = y + signed_radius * @math.cos(heading)
      let turned = heading + piece.forward * travelled / signed_radius
      x = cx + signed_radius * @math.sin(turned)
      y = cy - signed_radius * @math.cos(turned)
      heading = turned
    }
    remaining = remaining - travelled
    if remaining <= 0.0 {
      break
    }
  }
  @spec.vof([x, y, rs_wrap(heading)])
}

///|
/// How many times the path changes direction.
pub fn ReedsSheppPath::cusps(self : ReedsSheppPath) -> Int32 {
  let mut count = 0
  for i in 1..<self.segments.length() {
    if self.segments[i].forward != self.segments[i - 1].forward {
      count = count + 1
    }
  }
  count
}

///|
/// Every word that joins the two poses.
pub fn ReedsShepp::candidates(
  self : ReedsShepp,
  start~ : @vec.NDArray,
  goal~ : @vec.NDArray,
) -> Array[ReedsSheppPath] raise @spec.Refused {
  if @spec.vlen(start) < 3 || @spec.vlen(goal) < 3 {
    raise @spec.Refused::Dimension(got=@spec.vlen(start), want=3)
  }
  let radius = self.turning_radius
  let dx = @spec.vget(goal, 0) - @spec.vget(start, 0)
  let dy = @spec.vget(goal, 1) - @spec.vget(start, 1)
  let heading = @spec.vget(start, 2)
  let x = (dx * @math.cos(heading) + dy * @math.sin(heading)) / radius
  let y = (-dx * @math.sin(heading) + dy * @math.cos(heading)) / radius
  let phi = rs_wrap(@spec.vget(goal, 2) - heading)
  let paths : Array[ReedsSheppPath] = []
  for code in 0..<48 {
    let word = match ReedsSheppWord::of_code(code) {
      Some(found) => found
      None => continue
    }
    let params = match rs_parameters(word, x, y, phi) {
      Some(found) => found
      None => continue
    }
    let segments = rs_build(word, params, radius)
    let mut total = 0.0
    for segment in segments {
      total = total + segment.length
    }
    paths.push({ word, segments, length: total, origin: start, radius, })
  }
  paths
}

///|
/// The shortest path between two `(x, y, heading)` poses, reversing as needed.
pub fn ReedsShepp::path(
  self : ReedsShepp,
  start~ : @vec.NDArray,
  goal~ : @vec.NDArray,
) -> ReedsSheppPath raise @spec.Refused {
  let paths = self.candidates(start~, goal~)
  let mut best : ReedsSheppPath? = None
  for path in paths {
    match best {
      None => best = Some(path)
      Some(current) => if path.length < current.length { best = Some(path) }
    }
  }
  match best {
    Some(path) => path
    None => raise @spec.Refused::Unreachable
  }
}

///|
/// Continuous-curvature Euler spiral (Clothoid) segment with linear curvature
/// `kappa(s) = kappa0 + dk * s` over arc length `s in [0, length]`.
#derive(Eq, Debug)
pub(all) struct Clothoid {
  /// Initial position X.
  x0 : Double
  /// Initial position Y.
  y0 : Double
  /// Initial heading angle (rad).
  theta0 : Double
  /// Initial curvature (1/m).
  kappa0 : Double
  /// Curvature rate (1/m^2).
  dk : Double
  /// Total arc length (m).
  length : Double
}

///|
/// Evaluates `(x, y, heading, curvature)` along the clothoid at arc length `s`
/// using composite Simpson quadrature over `steps` sub-intervals.
pub fn Clothoid::at(
  self : Clothoid,
  s : Double,
  steps~ : Int32 = 16,
) -> (Double, Double, Double, Double) {
  let clamped = if s < 0.0 {
    0.0
  } else if s > self.length {
    self.length
  } else {
    s
  }
  let n = if steps < 2 { 2 } else if steps % 2 == 1 { steps + 1 } else { steps }
  let h = clamped / n.to_double()
  let mut ix = 0.0
  let mut iy = 0.0
  for i in 0..<=n {
    let u = h * i.to_double()
    let th = self.theta0 + self.kappa0 * u + 0.5 * self.dk * u * u
    let w = if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }
    ix = ix + w * @math.cos(th)
    iy = iy + w * @math.sin(th)
  }
  let scale = h / 3.0
  let theta = self.theta0 +
    self.kappa0 * clamped +
    0.5 * self.dk * clamped * clamped
  let kappa = self.kappa0 + self.dk * clamped
  (self.x0 + scale * ix, self.y0 + scale * iy, rs_wrap(theta), kappa)
}

///|
/// Curvature at arc length `s`.
pub fn Clothoid::curvature(self : Clothoid, s : Double) -> Double {
  self.kappa0 + self.dk * s
}

///|
pub impl @spec.Space for ReedsShepp with fn sample(self, rng) {
  let x = (@rand.random(rng) * 2.0 - 1.0) * self.extent
  let y = (@rand.random(rng) * 2.0 - 1.0) * self.extent
  let heading = @rand.random(rng) * rs_full_turn - rs_half_turn
  @spec.vof([x, y, heading])
}

///|
pub impl @spec.Space for ReedsShepp with fn distance(self, a, b) {
  self.path(start=a, goal=b).length catch {
    _ => {
      let dx = @spec.vget(b, 0) - @spec.vget(a, 0)
      let dy = @spec.vget(b, 1) - @spec.vget(a, 1)
      (dx * dx + dy * dy).sqrt()
    }
  }
}

///|
pub impl @spec.Space for ReedsShepp with fn interpolate(self, a, b, t) {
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
pub extend ReedsShepp with @spec.Space::{sample, distance, interpolate}

///|
pub extend ReedsSheppSegment with @debug.Debug::{to_repr}

///|
pub extend ReedsSheppPath with @debug.Debug::{to_repr}

///|
pub extend ReedsShepp with @debug.Debug::{to_repr}

///|
pub extend ReedsSheppWord with @debug.Debug::{to_repr}
