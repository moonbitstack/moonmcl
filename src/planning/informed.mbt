// An RRT* that only samples where a path shorter than the best one could still
// run: the ellipse whose foci are the start and the goal.

///|
/// An informed RRT* sampling inside the best-cost prolate hyperellipsoid.
pub(all) struct InformedRrtStar {
  space : &@spec.Space
  validity : &@spec.Validity
  step : Double
  goal_bias : Double
  neighbourhood : Double
  rng : &@rand_contract.Rng
}

///|
/// An informed RRT* seeded from the best path found so far.
pub fn InformedRrtStar::new(
  space~ : &@spec.Space,
  validity~ : &@spec.Validity,
  step~ : Double = 0.1,
  goal_bias~ : Double = 0.05,
  neighbourhood~ : Double = 0.3,
  seed~ : Int32 = 0,
) -> InformedRrtStar raise @spec.Refused {
  if step <= 0.0 {
    raise @spec.Refused::Gain(got=step)
  }
  if neighbourhood <= 0.0 {
    raise @spec.Refused::Gain(got=neighbourhood)
  }
  {
    space,
    validity,
    step,
    goal_bias,
    neighbourhood,
    rng: @rand.seeded(seed_bytes(seed)),
  }
}

///|
pub impl @spec.Planner for InformedRrtStar with fn plan(
  self,
  start,
  goal,
  budget,
) {
  let tree = Tree::new(start)
  let mut best : Array[@vec.NDArray]? = None
  let mut best_cost = 1.0e30
  for _ in 0..<budget.iterations {
    let mut target = self.space.sample(self.rng)
    let mut attempts = 0
    while best_cost < 1.0e29 && attempts < 64 {
      if self.space.distance(start, target) + self.space.distance(target, goal) <=
        best_cost {
        break
      }
      target = self.space.sample(self.rng)
      attempts = attempts + 1
    }
    let (nearest, nearest_dist, target_near) = tree.nearest_and_near(
      self.space,
      target,
      self.neighbourhood,
    )
    let (candidate, step_dist, near) = if nearest_dist <= self.step ||
      nearest_dist == 0.0 {
      (@spec.vclone(target), nearest_dist, target_near)
    } else {
      let steered = self.space.interpolate(
        tree.nodes[nearest],
        target,
        self.step / nearest_dist,
      )
      (
        steered,
        self.space.distance(tree.nodes[nearest], steered),
        tree.near(self.space, steered, self.neighbourhood),
      )
    }
    if !self.validity.motion(self.space, tree.nodes[nearest], candidate) {
      continue
    }
    let mut parent = nearest
    let mut cost = tree.costs[nearest] + step_dist
    for k in 0..<near.length() {
      let (i, edge) = near[k]
      let through = tree.costs[i] + edge
      if through < cost &&
        self.validity.motion(self.space, tree.nodes[i], candidate) {
        parent = i
        cost = through
      }
    }
    let index = tree.push(candidate, parent, cost)
    rewire(
      self.space,
      self.validity,
      tree,
      candidate,
      index,
      parent,
      cost,
      near,
    )
    let to_goal = self.space.distance(candidate, goal)
    if cost + to_goal < best_cost &&
      self.validity.motion(self.space, candidate, goal) {
      let finish = tree.push(goal, index, cost + to_goal)
      best = Some(tree.path(finish))
      best_cost = cost + to_goal
    }
  }
  match best {
    Some(path) => path
    None =>
      raise @spec.Refused::Exceeded(
        limit=budget.iterations,
        got=budget.iterations,
      )
  }
}

///|
pub extend InformedRrtStar with @spec.Planner::{plan}
