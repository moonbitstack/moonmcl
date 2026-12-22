---
name: moonmcl
description: "Motion control for MoonBit: contracts for plants, controllers, estimators, trajectories and planners, with PID and LQR/MPC control, Kalman and particle filtering, jerk-limited trajectories, sampling-based planning over Dubins and Reeds-Shepp car spaces, and robot kinematics. Use when writing a control loop, a state estimator, a motion profile, a path planner or robot kinematics in MoonBit."
---

# moonmcl

A motion-control library built around contracts: implement `Model`, `Controller`,
`Estimator`, `Trajectory`, `Kinematics`, `Space`, `Validity` or `Planner`, and
every algorithm in the library takes your type without a change here.

```sh
moon add moonbitstack/moonmcl
```

Import the whole surface under one alias, or one package on its own
(`"moonbitstack/moonmcl/control"` and so on).

```moonbit
import {
  "moonbitstack/moonmcl" @mctl,
}
```

## Run a control loop

Every controller implements `Controller`: a reference, a measurement and a
period in, a command out. The PID family also has a scalar entry point.

```moonbit
let pid = @mctl.Pid::new(config=@mctl.pid_gains(kp=2.0, ki=0.5, kd=0.1))
let mut y = 0.0
for _ in 0..<100 {
  let u = pid.command(reference=1.0, measurement=y, dt=0.02)
  y = y + 0.02 * (u - y)
}
assert_eq(y > 0.7, true)
```

Combinators take `&Controller`, so saturation, rate limiting and cascades work
on a controller you wrote yourself:

```moonbit
let raw = @mctl.Pid::new(config=@mctl.pid_gains(kp=10.0))
let limited = @mctl.Saturating::new(inner=raw, output={ low: -1.0, high: 1.0 })
let command = limited.update(@mctl.vof([1.0]), @mctl.vof([0.0]), 0.1)
assert_eq(@mctl.vget(command, 0), 1.0)
```

## Filter your own plant

Give a plant `step` and `observe` and the extended, unscented and particle
filters all take it; the Jacobians come from the contract by central
differences, and a plant that knows them can override the default methods.

```moonbit
let plant = @mctl.Dynamics::new(
  f=fn (x, u, dt) {
    ignore(u)
    @mctl.vof([@mctl.vget(x, 0) + dt])
  },
  h=fn (x) { @mctl.vof([@mctl.vget(x, 0)]) },
)
let filter = @mctl.ExtendedKalman::new(
  model=plant,
  process=@mctl.mof([[0.01]]),
  measurement=@mctl.mof([[0.1]]),
  state=@mctl.vof([0.0]),
  covariance=@mctl.mof([[1.0]]),
)
filter.predict(@mctl.vof([0.0]), 1.0)
filter.correct(@mctl.vof([1.0]))
assert_eq(@mctl.vlen(filter.state()), 1)
```

## Plan in your own space

A space says how to draw a state, how far two are and how to walk between them;
a validity oracle says what is free. Every sampling planner is written against
those two.

```moonbit
let space : &@spec.Space = @mctl.GridSpace::new(@grid.Grid::new(10, 10))
let validity : &@spec.Validity = @mctl.GridSpace::new(@grid.Grid::new(10, 10))
let planner : &@spec.Planner = @mctl.Rrt::new(space=space, validity=validity, step=1.0)
let path = planner.plan(
  @mctl.vof([0.0, 0.0]),
  @mctl.vof([9.0, 9.0]),
  { iterations: 800, seconds: None },
)
assert_eq(path.length() >= 2, true)
```

## Smooth a recorded run

A filter is causal, so its early estimates ignore the measurements that came
after them. `rts` walks a recorded run backwards and pulls every estimate towards
what the step after it implies. It takes the filtered means and covariances and
the transitions between them, returns them refined, and starts from the last
entry, which comes back untouched.

```moonbit
let states = [@mctl.vof([0.0, 1.0]), @mctl.vof([0.1, 1.02])]
let covariances = [@mctl.meye(2), @mctl.meye(2)]
let (smoothed, _) = @mctl.rts(
  states~,
  covariances~,
  transitions=[@mctl.mof([[1.0, 0.1], [0.0, 1.0]])],
  process=@mctl.mof([[0.01, 0.0], [0.0, 0.01]]),
)
assert_eq(smoothed.length(), 2)
```

## Put a continuous plant on a clock

A plant given in physical units is continuous; the filter and the predictive
controller want a discrete record. `discretize` converts it by zero-order hold —
the input held over the period, which is what a digital controller does — and by
the trapezoidal rule or forward Euler when a model was written for those. A record
that is already discrete keeps its period and refuses another.

```moonbit
let plant = @mctl.StateSpace::continuous(
  a=@mctl.mof([[0.0, 1.0], [0.0, 0.0]]),
  b=@mctl.mof([[0.0], [1.0]]),
  c=@mctl.mof([[1.0, 0.0]]),
  d=@mctl.mzeros(1, 1),
)
let held = plant.discretize(dt=0.1)
assert_eq(held.is_discrete(), true)
assert_eq(@mctl.mget(held.a, 0, 1) > 0.09, true)
```

## Drive a car, or plan in its space

`Dubins` and `ReedsShepp` are state spaces: a pose is a state, `distance` is the
length of the shortest path the car can drive, and `interpolate` walks that path.
Use them directly for a shortest path, or hand one to a sampling planner so every
edge of the tree is drivable.

```moonbit
let car = @mctl.ReedsShepp::new(turning_radius=1.0)
let start = @mctl.vof([0.0, 0.0, 0.0])
let goal = @mctl.vof([-2.0, 0.8, 0.5])
let path = car.path(start~, goal~)
assert_eq(@mctl.vget(path.at(path.length), 0).abs() < 2.000001, true)
assert_eq(path.cusps() >= 0, true)
```

```moonbit
let space : &@spec.Space = @mctl.ReedsShepp::new(turning_radius=0.6)
let validity : &@spec.Validity = @mctl.GridSpace::new(@grid.Grid::new(10, 10))
let planner : &@spec.Planner = @mctl.RrtStar::new(space=space, validity=validity, step=0.5)
let path = planner.plan(
  @mctl.vof([-2.0, 0.0, 0.0]),
  @mctl.vof([2.0, 0.0, 0.0]),
  { iterations: 1500, seconds: None },
)
assert_eq(path.length() >= 2, true)
```

## Rules that bite

- All vectors and matrices use `@moonvec.NDArray`; decompositions delegate to
  `@moonvec/linalg`; rigid-body poses use `@moonmath/lie`; MPC QPs delegate to
  `@moonopt/qp`. Use `@mctl.{vof,vget,vset,mof,mget,mset,meye,mzeros}` or
  import `moonbitstack/moonmcl/spec`.

- Units are SI and angles are radians; a plane pose is `(x, y, theta)` with
  `theta` counter-clockwise. Use `Pose3` (over `moonmath/f64`) for 3D SE(3)
  transforms (`from_rpy`, `from_axis_angle`, `compose`, `inverse`, `interpolate`,
  `to_dual_quat`, `to_mat4`, `to_se3_mat`).
- Controllers and trackers keep state. Call `reset` between runs, or the
  integrator and the previous measurement carry over.
- `Vec` and `Mat` arithmetic aborts on a shape mismatch: that is a programming
  error. The routines that factorise a matrix or solve for a motion report
  `Refused` instead, because there the shape comes from data.
- `Estimator::predict` does not raise; `correct` does. A filter built from a
  model with the wrong dimensions refuses on construction.
- The modelling predictive controller needs a *discrete* `StateSpace`; a
  continuous record is refused rather than silently integrated.
- A jerk-limited profile refuses a boundary velocity that points against the
  direction of travel, and one that would have to reverse mid-move; it is written
  for one direction.
- A non-zero start or end acceleration is folded into the first or last ramp, so
  a chained move keeps the acceleration the previous one ended with instead of
  paying for a stop in acceleration.
