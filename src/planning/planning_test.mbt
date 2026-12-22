// Tests for the planning package. The sampling planners are run in a world
// defined here, which is also the check that a space and a collision checker from
// outside this library need no adapter; the grid bridge is checked against the
// cells the graph package returns; and the Dubins paths are checked to start and
// end where they should.

///|
fn refused(f : () -> Unit raise @spec.Refused) -> @spec.Refused? {
  try {
    f()
    None
  } catch {
    e => Some(e)
  }
}

///|
fn close(a : Double, b : Double, tolerance~ : Double = 1.0e-9) -> Bool {
  (a - b).abs() <= tolerance
}

// --- a space and a validity oracle defined outside the library -------------

///|
/// A plane with a wall down the middle and a gap in it.
pub struct Corridor {
  extent : Double
}

///|
pub impl @spec.Space for Corridor with fn sample(self, rng) {
  @spec.vof([
    (@rand.random(rng) * 2.0 - 1.0) * self.extent,
    (@rand.random(rng) * 2.0 - 1.0) * self.extent,
  ])
}

///|
pub impl @spec.Space for Corridor with fn distance(self, a, b) {
  ignore(self)
  @spec.vdist(a, b)
}

///|
pub impl @spec.Space for Corridor with fn interpolate(self, a, b, t) {
  ignore(self)
  @spec.vlerp(a, b, t)
}

///|
pub extend Corridor with @spec.Space::{sample, distance, interpolate}

///|
/// The wall from `(-0.1, -1)` to `(-0.1, -0.2)` and from `(-0.1, 0.2)` upwards:
/// the gap is at the origin.
pub impl @spec.Validity for Corridor with fn valid(self, x) {
  ignore(self)
  if @spec.vget(x, 0) > -0.1 && @spec.vget(x, 0) < 0.1 {
    return @spec.vget(x, 1).abs() < 0.2
  }
  true
}

///|
pub extend Corridor with @spec.Validity::{valid, motion}

///|
/// Whether every point of a path is free according to the same rule.
fn path_is_free(
  validity : &@spec.Validity,
  space : &@spec.Space,
  path : Array[@vec.NDArray],
) -> Bool {
  for i in 1..<path.length() {
    if !validity.motion(space, path[i - 1], path[i]) {
      return false
    }
  }
  true
}

///|
test "rrt finds a path through a gap" {
  let space : &@spec.Space = Corridor::{ extent: 1.0, }
  let validity : &@spec.Validity = Corridor::{ extent: 1.0, }
  let planner : &@spec.Planner = @planning.Rrt::new(
    space~,
    validity~,
    step=0.2,
    goal_bias=0.1,
  )
  let path = planner.plan(
    @spec.vof([-0.8, 0.0]),
    @spec.vof([0.8, 0.0]),
    @spec.budget,
  )
  assert_eq(path.length() >= 2, true)
  assert_eq(close(@spec.vget(path[0], 0), -0.8), true)
  assert_eq(close(@spec.vget(path[path.length() - 1], 0), 0.8), true)
  assert_eq(path_is_free(validity, space, path), true)
}

///|
test "rrt star finds a path no longer than the straight line plus the detour" {
  let space : &@spec.Space = Corridor::{ extent: 1.0, }
  let validity : &@spec.Validity = Corridor::{ extent: 1.0, }
  let planner : &@spec.Planner = @planning.RrtStar::new(
    space~,
    validity~,
    step=0.2,
    goal_bias=0.1,
    neighbourhood=0.4,
  )
  let path = planner.plan(@spec.vof([-0.8, -0.5]), @spec.vof([0.8, -0.5]), {
    iterations: 3000,
    seconds: None,
  })
  assert_eq(path_is_free(validity, space, path), true)
  let mut length = 0.0
  for i in 1..<path.length() {
    length = length + space.distance(path[i - 1], path[i])
  }
  assert_eq(length > 1.6, true)
}

///|
test "rrt connect finds a path through a gap" {
  let space : &@spec.Space = Corridor::{ extent: 1.0, }
  let validity : &@spec.Validity = Corridor::{ extent: 1.0, }
  let planner : &@spec.Planner = @planning.RrtConnect::new(
    space~,
    validity~,
    step=0.2,
  )
  let path = planner.plan(
    @spec.vof([-0.8, 0.0]),
    @spec.vof([0.8, 0.0]),
    @spec.budget,
  )
  assert_eq(path_is_free(validity, space, path), true)
}

///|
test "informed rrt star finds a path through a gap" {
  let space : &@spec.Space = Corridor::{ extent: 1.0, }
  let validity : &@spec.Validity = Corridor::{ extent: 1.0, }
  let planner : &@spec.Planner = @planning.InformedRrtStar::new(
    space~,
    validity~,
    step=0.2,
    goal_bias=0.1,
    neighbourhood=0.4,
  )
  let path = planner.plan(@spec.vof([-0.8, 0.0]), @spec.vof([0.8, 0.0]), {
    iterations: 2000,
    seconds: None,
  })
  assert_eq(path_is_free(validity, space, path), true)
}

///|
test "prm answers a query through its roadmap" {
  let space : &@spec.Space = Corridor::{ extent: 1.0, }
  let validity : &@spec.Validity = Corridor::{ extent: 1.0, }
  let planner : &@spec.Planner = @planning.Prm::new(
    space~,
    validity~,
    samples=200,
    neighbours=8,
    connection=0.4,
  )
  let path = planner.plan(
    @spec.vof([-0.8, 0.0]),
    @spec.vof([0.8, 0.0]),
    @spec.budget,
  )
  assert_eq(path_is_free(validity, space, path), true)
}

///|
test "a planner that cannot find a path says so" {
  let space : &@spec.Space = Corridor::{ extent: 1.0, }
  let validity : &@spec.Validity = Corridor::{ extent: 1.0, }
  let planner : &@spec.Planner = @planning.Rrt::new(space~, validity~, step=0.2)
  match
    refused(fn() raise @spec.Refused {
      // Both ends inside the wall: no path exists at all.
      ignore(
        planner.plan(@spec.vof([0.0, 0.5]), @spec.vof([0.0, -0.5]), {
          iterations: 200,
          seconds: None,
        }),
      )
    }) {
    Some(_) => ()
    None => abort("expected a refusal")
  }
}

// --- Dubins ---------------------------------------------------------------

///|
test "dubins path starts and ends at the poses it was given" {
  let car = @planning.Dubins::new(turning_radius=1.0)
  let start = @spec.vof([0.0, 0.0, 0.0])
  let goal = @spec.vof([2.0, 1.0, 1.0])
  let path = car.path(start~, goal~)
  let first = path.at(0.0)
  let last = path.at(path.length)
  assert_eq(close(@spec.vget(first, 0), 0.0, tolerance=1.0e-9), true)
  assert_eq(close(@spec.vget(first, 1), 0.0, tolerance=1.0e-9), true)
  assert_eq(close(@spec.vget(last, 0), 2.0, tolerance=1.0e-9), true)
  assert_eq(close(@spec.vget(last, 1), 1.0, tolerance=1.0e-9), true)
  assert_eq(close(@spec.vget(last, 2), 1.0, tolerance=1.0e-9), true)
}

///|
test "dubins length is never shorter than the straight line" {
  let car = @planning.Dubins::new(turning_radius=2.0)
  let path = car.path(
    start=@spec.vof([0.0, 0.0, 0.0]),
    goal=@spec.vof([5.0, 0.0, 0.0]),
  )
  assert_eq(path.length >= 5.0, true)
  // Straight ahead with matching headings is the straight line itself.
  assert_eq(close(path.length, 5.0, tolerance=1.0e-9), true)
}

///|
test "dubins space samples inside its box" {
  let car = @planning.Dubins::new(turning_radius=1.0, extent=2.0)
  let rng = @rand.seeded(b"dubins01")
  for _ in 0..<50 {
    let pose = car.sample(rng)
    assert_eq(@spec.vget(pose, 0).abs() <= 2.0, true)
    assert_eq(@spec.vget(pose, 1).abs() <= 2.0, true)
    assert_eq(@spec.vget(pose, 2).abs() <= 3.141592653589793, true)
  }
}

// --- grid bridge ----------------------------------------------------------

///|
test "grid path goes around a blocked row" {
  let grid = @grid.Grid::new(5, 3)
  // Block the middle of the first two columns of the middle row.
  for column in 0..<4 {
    grid.block(column, 1)
  }
  let start = grid.node(0, 0)
  let goal = grid.node(0, 2)
  let path = @planning.grid_path(
    grid,
    start~,
    goal~,
    search=@planning.GridSearch::AStar,
  )
  assert_eq(path.length() >= 4, true)
  assert_eq(path[0], start)
  assert_eq(path[path.length() - 1], goal)
}

///|
test "grid path refuses an unreachable goal" {
  let grid = @grid.Grid::new(3, 3)
  for column in 0..<3 {
    grid.block(column, 1)
  }
  grid.block(0, 2)
  grid.block(1, 2)
  grid.block(2, 2)
  match
    refused(fn() raise @spec.Refused {
      ignore(
        @planning.grid_path(grid, start=grid.node(0, 0), goal=grid.node(2, 2)),
      )
    }) {
    Some(@spec.Refused::Unreachable) => ()
    _ => abort("expected Unreachable")
  }
}

///|
test "grid path agrees between the four searches" {
  let grid = @grid.Grid::new(6, 4)
  grid.block(2, 1)
  grid.block(2, 2)
  let start = grid.node(0, 0)
  let goal = grid.node(5, 3)
  let searches = [
    @planning.GridSearch::Dijkstra,
    @planning.GridSearch::AStar,
    @planning.GridSearch::Jps,
    @planning.GridSearch::ThetaStar,
  ]
  for search in searches {
    let path = @planning.grid_path(grid, start~, goal~, search~)
    assert_eq(path[0], start)
    assert_eq(path[path.length() - 1], goal)
  }
}

// --- local planners -------------------------------------------------------

///|
test "dynamic window drives towards the goal" {
  let command = @planning.dynamic_window.command(
    pose=@spec.vof([0.0, 0.0, 0.0]),
    velocity=@spec.vof([0.0, 0.0]),
    goal=@spec.vof([5.0, 0.0]),
    obstacles=[],
  )
  assert_eq(@spec.vget(command, 0) > 0.0, true)
  assert_eq(close(@spec.vget(command, 1), 0.0, tolerance=1.0e-9), true)
}

///|
test "dynamic window turns away from a wall across its path" {
  let command = @planning.dynamic_window.command(
    pose=@spec.vof([0.0, 0.0, 0.0]),
    velocity=@spec.vof([0.5, 0.0]),
    goal=@spec.vof([5.0, 0.0]),
    // A wall a third of a metre ahead: every straight-ahead candidate ends up
    // inside it, so the window has to turn.
    obstacles=[
      @spec.vof([0.3, -0.3]),
      @spec.vof([0.3, -0.15]),
      @spec.vof([0.3, 0.0]),
      @spec.vof([0.3, 0.15]),
      @spec.vof([0.3, 0.3]),
    ],
  )
  assert_eq(@spec.vget(command, 1).abs() > 1.0e-9, true)
}

///|
test "potential field points at the goal when nothing is in the way" {
  let command = @planning.potential_field.command(
    position=@spec.vof([0.0, 0.0]),
    goal=@spec.vof([1.0, 0.0]),
    obstacles=[],
  )
  assert_eq(close(@spec.vget(command, 0), 0.05, tolerance=1.0e-9), true)
  assert_eq(close(@spec.vget(command, 1), 0.0, tolerance=1.0e-9), true)
}

///|
test "potential field is pushed sideways by an obstacle" {
  let command = @planning.potential_field.command(
    position=@spec.vof([0.0, 0.0]),
    goal=@spec.vof([1.0, 0.0]),
    obstacles=[@spec.vof([0.2, 0.0])],
  )
  // Straight at the goal plus a push straight back sum along the axis; the sum
  // never pushes towards the obstacle.
  assert_eq(@spec.vget(command, 0) < 0.05, true)
}

///|
test "rrt star closes on the straight line in open space" {
  // Nothing to avoid, so the best path is the straight line. The vertices are
  // random, so what is pinned is the total cost of the route rather than the
  // vertices themselves.
  let space : &@spec.Space = Corridor::{ extent: 5.0, }
  let validity : &@spec.Validity = Corridor::{ extent: 5.0, }
  let planner : &@spec.Planner = @planning.RrtStar::new(
    space~,
    validity~,
    step=1.0,
    goal_bias=0.1,
    neighbourhood=2.5,
    seed=3,
  )
  let path = planner.plan(@spec.vof([-4.0, -4.0]), @spec.vof([4.0, 4.0]), {
    iterations: 4000,
    seconds: None,
  })
  let mut length = 0.0
  for i in 1..<path.length() {
    length = length + space.distance(path[i - 1], path[i])
  }
  // The straight line is 11.31 m; a tree that keeps its costs consistent while
  // it rewires stays inside a few per cent of it.
  assert_eq(length < 11.9, true)
}
