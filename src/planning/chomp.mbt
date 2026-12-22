// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// CHOMP covariant gradient trajectory smoother over signed-distance obstacle
// fields and BIT*-style batch-informed asymptotically optimal planner.

///|
/// Smooths a piecewise-linear waypoint trajectory with fixed endpoints using
/// CHOMP-style covariant gradient descent balancing smoothness (`A = D^T D`)
/// against obstacle repulsion derived from a signed-distance function `sdf`
/// (positive in free space, negative inside obstacles).
pub fn chomp(
  waypoints : Array[@vec.NDArray],
  sdf : (@vec.NDArray) -> Double,
  clearance~ : Double = 0.5,
  obs_weight~ : Double = 5.0,
  step_size~ : Double = 0.05,
  iterations~ : Int32 = 80,
) -> Array[@vec.NDArray] {
  let n = waypoints.length()
  if n <= 2 {
    return waypoints.map(fn(w) { @spec.vclone(w) })
  }
  let dim = @spec.vlen(waypoints[0])
  let xi = waypoints.map(fn(w) { @spec.vclone(w) })
  let eps = 1.0e-4
  for _it in 0..<iterations {
    let grads : Array[@vec.NDArray] = Array::makei(n, fn(_) {
      @spec.vzeros(dim)
    })
    for i in 1..<(n - 1) {
      let g = grads[i]
      // Discrete Laplacian smoothness gradient: 2*x_i - x_{i-1} - x_{i+1}
      for d in 0..<dim {
        let gs = 2.0 * @spec.vget(xi[i], d) -
          @spec.vget(xi[i - 1], d) -
          @spec.vget(xi[i + 1], d)
        @spec.vset(g, d, gs)
      }
      // Obstacle cost gradient via central difference of SDF
      let dist = sdf(xi[i])
      if dist < clearance {
        let pen = clearance - dist
        let mag = -obs_weight * pen
        for d in 0..<dim {
          let p_plus = @spec.vclone(xi[i])
          let p_minus = @spec.vclone(xi[i])
          @spec.vset(p_plus, d, @spec.vget(xi[i], d) + eps)
          @spec.vset(p_minus, d, @spec.vget(xi[i], d) - eps)
          let d_sdf = (sdf(p_plus) - sdf(p_minus)) / (2.0 * eps)
          @spec.vset(g, d, @spec.vget(g, d) + mag * d_sdf)
        }
      }
    }
    // Precondition interior gradients with A^-1 (tridiagonal 2 on diag, -1 on
    // off-diagonals) via Thomas algorithm for covariant trajectory updates.
    let m = n - 2
    let cp = Array::make(m, 0.0)
    let dp = Array::make(m, 0.0)
    let sol = Array::make(m, 0.0)
    for d in 0..<dim {
      cp[0] = -0.5
      dp[0] = 0.5 * @spec.vget(grads[1], d)
      for k in 1..<m {
        let denom = 2.0 + cp[k - 1]
        cp[k] = -1.0 / denom
        dp[k] = (@spec.vget(grads[k + 1], d) + dp[k - 1]) / denom
      }
      sol[m - 1] = dp[m - 1]
      let mut k = m - 2
      while k >= 0 {
        sol[k] = dp[k] - cp[k] * sol[k + 1]
        k = k - 1
      }
      for k in 0..<m {
        @spec.vset(xi[k + 1], d, @spec.vget(xi[k + 1], d) - step_size * sol[k])
      }
    }
  }
  xi
}

///|
/// Batch-Informed Trees (`BIT*`) asymptotically optimal planner using an
/// informed ellipsoidal heuristic over any `Space` and `Validity` oracle.
pub struct BitStar {
  space : &@spec.Space
  validity : &@spec.Validity
  batch_size : Int32
  radius : Double
  seed : Int32
}

///|
/// Constructs a `BitStar` planner with batch size, connection radius, and RNG seed.
pub fn BitStar::new(
  space~ : &@spec.Space,
  validity~ : &@spec.Validity,
  batch_size~ : Int32 = 32,
  radius~ : Double = 2.0,
  seed~ : Int32 = 1,
) -> BitStar {
  { space, validity, batch_size, radius, seed, }
}

///|
pub impl @spec.Planner for BitStar with fn plan(self, start, goal, budget) {
  if !self.validity.valid(start) || !self.validity.valid(goal) {
    raise @spec.Refused::Unreachable
  }
  if self.validity.motion(self.space, start, goal) {
    return [@spec.vclone(start), @spec.vclone(goal)]
  }
  let rng = @rand.seeded(
    Bytes::from_array([
      (self.seed & 0xFF).to_byte(),
      ((self.seed >> 8) & 0xFF).to_byte(),
      ((self.seed >> 16) & 0xFF).to_byte(),
      ((self.seed >> 24) & 0xFF).to_byte(),
    ])[:],
  )
  let nodes : Array[@vec.NDArray] = [@spec.vclone(start), @spec.vclone(goal)]
  let parent : Array[Int32] = [-1, -1]
  let g_cost : Array[Double] = [0.0, 1.0e30]
  let mut best_cost = 1.0e30
  let mut drawn = 0
  while drawn < budget.iterations {
    let take = if budget.iterations - drawn < self.batch_size {
      budget.iterations - drawn
    } else {
      self.batch_size
    }
    drawn = drawn + take
    let prev_len = nodes.length()
    for _ in 0..<take {
      let s = self.space.sample(rng)
      if !self.validity.valid(s) {
        continue
      }
      let h = self.space.distance(start, s) + self.space.distance(s, goal)
      if h >= best_cost {
        continue
      }
      nodes.push(s)
      parent.push(-1)
      g_cost.push(1.0e30)
    }
    // Greedy edge relaxation over newly added batch vertices
    for i in prev_len..<nodes.length() {
      let mut best_p = -1
      let mut best_g = 1.0e30
      for j in 0..<nodes.length() {
        if j == i || j == 1 || g_cost[j] >= 1.0e29 {
          continue
        }
        let d = self.space.distance(nodes[j], nodes[i])
        if d <= self.radius && g_cost[j] + d < best_g {
          if self.validity.motion(self.space, nodes[j], nodes[i]) {
            best_g = g_cost[j] + d
            best_p = j
          }
        }
      }
      if best_p >= 0 {
        parent[i] = best_p
        g_cost[i] = best_g
        let dg = self.space.distance(nodes[i], goal)
        if dg <= self.radius &&
          best_g + dg < best_cost &&
          self.validity.motion(self.space, nodes[i], goal) {
          best_cost = best_g + dg
          parent[1] = i
          g_cost[1] = best_cost
        }
      }
    }
  }
  if parent[1] < 0 {
    raise @spec.Refused::Unreachable
  }
  let path : Array[@vec.NDArray] = []
  let mut cur = 1
  while cur >= 0 {
    path.push(@spec.vclone(nodes[cur]))
    cur = parent[cur]
  }
  path.rev_in_place()
  path
}

///|
pub extend BitStar with @spec.Planner::{plan}
