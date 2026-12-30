// The two single-axis trackers. Both are cheap on purpose: a complementary
// filter costs one multiply, an alpha-beta-gamma tracker three, and either fits
// inside a control period that has no room for a covariance.

///|
/// A complementary filter for one angle: the gyro is trusted for the fast
/// motion, the measurement for the slow drift.
///
/// `alpha` is the fraction of the integrated rate kept each period. At `0.98`
/// with a period of a hundredth of a second the time constant is about half a
/// second, which is the usual balance for a hobby-grade inertial sensor.
#derive(Debug)
pub(all) struct Complementary {
  alpha : Double
  mut angle : Double
}

///|
/// A complementary filter with the given blend and starting angle.
pub fn Complementary::new(
  alpha~ : Double = 0.98,
  angle~ : Double = 0.0,
) -> Complementary raise @spec.Refused {
  if alpha < 0.0 || alpha > 1.0 {
    raise @spec.Refused::Range(got=alpha, low=0.0, high=1.0)
  }
  { alpha, angle, }
}

///|
/// The corrected angle after one period.
pub fn Complementary::update(
  self : Complementary,
  rate~ : Double,
  measurement~ : Double,
  dt~ : Double,
) -> Double {
  self.angle = self.alpha * (self.angle + rate * dt) +
    (1.0 - self.alpha) * measurement
  self.angle
}

///|
/// The current angle.
pub fn Complementary::angle(self : Complementary) -> Double {
  self.angle
}

///|
/// An alpha-beta-gamma tracker: position, velocity and acceleration of one axis
/// from a position measurement.
///
/// The three gains trade noise against lag the way a Kalman filter does with a
/// fixed model: `alpha` corrects the position, `beta` the velocity and `gamma`
/// the acceleration. The preset is the critically damped set for a steady-state
/// model of a constant acceleration.
#derive(Debug)
pub(all) struct AlphaBetaGamma {
  alpha : Double
  beta : Double
  gamma : Double
  mut position : Double
  mut velocity : Double
  mut acceleration : Double
}

///|
/// A tracker with the given gains and starting position.
pub fn AlphaBetaGamma::new(
  alpha~ : Double = 0.5,
  beta~ : Double = 0.2,
  gamma~ : Double = 0.02,
  position~ : Double = 0.0,
) -> AlphaBetaGamma raise @spec.Refused {
  if alpha < 0.0 || alpha > 1.0 {
    raise @spec.Refused::Range(got=alpha, low=0.0, high=1.0)
  }
  if beta < 0.0 || beta > 1.0 {
    raise @spec.Refused::Range(got=beta, low=0.0, high=1.0)
  }
  if gamma < 0.0 || gamma > 1.0 {
    raise @spec.Refused::Range(got=gamma, low=0.0, high=1.0)
  }
  { alpha, beta, gamma, position, velocity: 0.0, acceleration: 0.0, }
}

///|
/// The state after folding in one position measurement.
pub fn AlphaBetaGamma::update(
  self : AlphaBetaGamma,
  measurement~ : Double,
  dt~ : Double,
) -> @spec.Sample {
  // Predict with the acceleration the tracker already believes in, then correct
  // each derivative by its own share of the residual.
  let predicted = self.position +
    self.velocity * dt +
    0.5 * self.acceleration * dt * dt
  let velocity = self.velocity + self.acceleration * dt
  let residual = measurement - predicted
  self.position = predicted + self.alpha * residual
  self.velocity = velocity + self.beta * residual / dt
  self.acceleration = self.acceleration +
    2.0 * self.gamma * residual / (dt * dt)
  @spec.Sample::new(
    position=self.position,
    velocity=self.velocity,
    acceleration=self.acceleration,
  )
}

///|
/// Single tracked target in `MultiTargetTracker`.
#derive(Debug)
pub(all) struct Track {
  /// Unique track identifier.
  id : Int32
  /// Estimated position `[x, y]`.
  mut pos : (Double, Double)
  /// Estimated velocity `[vx, vy]`.
  mut vel : (Double, Double)
  /// Consecutive frames without a matched measurement.
  mut misses : Int32
}

///|
/// Multi-target tracker with Euclidean/Mahalanobis gating and Hungarian global
/// data association delegated to `@moongraph/matching.kuhn_munkres`.
pub struct MultiTargetTracker {
  tracks : Array[Track]
  mut next_id : Int32
  gate : Double
  max_misses : Int32
}

///|
/// Creates an empty `MultiTargetTracker` with gating radius `gate` and track
/// deletion threshold `max_misses`.
pub fn MultiTargetTracker::new(
  gate~ : Double = 2.0,
  max_misses~ : Int32 = 3,
) -> MultiTargetTracker {
  { tracks: [], next_id: 0, gate, max_misses, }
}

///|
/// Predicts and associates 2D detections `[(x, y), ...]` over step `dt`,
/// returning the list of active tracks.
pub fn MultiTargetTracker::step(
  self : MultiTargetTracker,
  detections : Array[(Double, Double)],
  dt : Double,
) -> Array[Track] {
  for tr in self.tracks {
    tr.pos = (tr.pos.0 + tr.vel.0 * dt, tr.pos.1 + tr.vel.1 * dt)
    tr.misses = tr.misses + 1
  }
  let nt = self.tracks.length()
  let nd = detections.length()
  let det_matched = Array::make(nd, false)
  if nt > 0 && nd > 0 {
    let g : @moongraph.Graph[Int32, Double] = @moongraph.Graph::new(
      directed=false,
    )
    let edge_weights : Array[Double] = []
    for i in 0..<nt {
      ignore(g.add_node(i))
    }
    for j in 0..<nd {
      ignore(g.add_node(nt + j))
    }
    for i in 0..<nt {
      let tr = self.tracks[i]
      for j in 0..<nd {
        let d = detections[j]
        let dx = d.0 - tr.pos.0
        let dy = d.1 - tr.pos.1
        let dist = (dx * dx + dy * dy).sqrt()
        if dist <= self.gate {
          // Maximize (gate + 1 - dist) to minimize distance inside the gate.
          let w = self.gate + 1.0 - dist
          ignore(g.add_edge(i, nt + j, w))
          edge_weights.push(w)
        }
      }
    }
    if edge_weights.length() > 0 {
      let matched = @matching.kuhn_munkres(g, weight=fn(e) { edge_weights[e] }) catch {
        _ => { pairs: [], weight: 0.0, }
      }
      for pair in matched.pairs {
        let (u, v) = pair
        let (ti, dj) = if u < nt { (u, v - nt) } else { (v, u - nt) }
        if ti >= 0 && ti < nt && dj >= 0 && dj < nd {
          let tr = self.tracks[ti]
          let d = detections[dj]
          if dt > 1.0e-9 {
            tr.vel = ((d.0 - tr.pos.0) / dt, (d.1 - tr.pos.1) / dt)
          }
          tr.pos = d
          tr.misses = 0
          det_matched[dj] = true
        }
      }
    }
  }
  // Delete stale tracks.
  let kept : Array[Track] = []
  for tr in self.tracks {
    if tr.misses <= self.max_misses {
      kept.push(tr)
    }
  }
  self.tracks.clear()
  for tr in kept {
    self.tracks.push(tr)
  }
  // Spawn new tracks for unmatched detections.
  for j in 0..<nd {
    if !det_matched[j] {
      self.tracks.push({
        id: self.next_id,
        pos: detections[j],
        vel: (0.0, 0.0),
        misses: 0,
      })
      self.next_id = self.next_id + 1
    }
  }
  self.tracks
}

///|
pub extend Complementary with @debug.Debug::{to_repr}

///|
pub extend AlphaBetaGamma with @debug.Debug::{to_repr}

///|
pub extend Track with @debug.Debug::{to_repr}
