# MoonMCL — MoonBit Motion Control Library

<p>
  <a href="https://moonbitstack.github.io/moonmcl"><b>Home</b></a> &nbsp;·&nbsp;
  <a href="https://moonbitstack.github.io/moonmcl/guide.html"><b>Guide</b></a> &nbsp;·&nbsp;
  <a href="https://moonbitstack.github.io/moonmcl/api.html"><b>API reference</b></a> &nbsp;·&nbsp;
  <a href="https://mooncakes.io/docs/moonbitstack/moonmcl"><b>mooncakes</b></a>
</p>

Motion control for robots, machines and simulations, written in MoonBit and laid
out contract first: a plant, a controller, an estimator, a trajectory, a
mechanism and a planner are each a trait, and every algorithm in the library is
written against those traits rather than against a concrete type. Implement one
of them for your own type and the filters, the combinators, the synchroniser and
the sampling planners take it — without a change to this repository.

```moonbit
import {
  "moonbitstack/moonmcl" @mctl,
}

// A jerk-limited move over twelve metres.
let profile = @mctl.scurve(distance=12.0, v_max=2.0, a_max=1.0, j_max=4.0)
let end = profile.sample(profile.duration())
assert_eq((end.position - 12.0).abs() < 1.0e-6, true)
assert_eq(end.velocity.abs() < 1.0e-6, true)
```

Install it and run the examples:

```sh
moon add moonbitstack/moonmcl
moon run src/examples/01-pid
```

## The contracts

| Trait | What a caller supplies | Who uses it |
|:--|:--|:--|
| `Model` | `step(x, u, dt)`, `observe(x)`, and optionally the two Jacobians | extended, unscented and particle filters; iterative LQR |
| `Controller` | `update(reference, measurement, dt)`, `reset` | cascade, saturation and rate limiting |
| `Estimator` | `predict(u, dt)`, `correct(z)`, `state`, `covariance` | anything that wants a filtered state |
| `Trajectory` | `duration`, `sample(t)` | multi-axis synchronisation |
| `Kinematics` | `forward(q)`, `inverse(x, seed?)`, optionally `jacobian(q)` | computed torque, Jacobian-based inverse kinematics |
| `Space` | `sample(rng)`, `distance(a, b)`, `interpolate(a, b, t)` | every sampling planner, Dubins, the grid |
| `Validity` | `valid(x)`, optionally `motion(space, a, b)` | every sampling planner |
| `Planner` | `plan(start, goal, budget)` | — |

The Jacobians are default methods: a plant that gives only `step` and `observe`
gets a central difference with the published step `jacobian_step`, and one that
knows its analytic Jacobian overrides the same method. `Validity::motion` is a
default too, walking the space's own interpolation in `motion_samples` steps.

```moonbit
import {
  "moonbitstack/moonmcl" @mctl,
  "moonbitstack/moonmcl/spec",
}

let plant = @mctl.Dynamics::new(
  f=fn (x, u, dt) {
    ignore(u)
    @spec.vof([@spec.vget(x, 0) + dt])
  },
  h=fn (x) { @spec.vof([@spec.vget(x, 0)]) },
)
let filter = @mctl.ExtendedKalman::new(
  model=plant,
  process=@spec.mof([[0.01]]),
  measurement=@spec.mof([[0.1]]),
  state=@spec.vof([0.0]),
  covariance=@spec.mof([[1.0]]),
)
filter.predict(@spec.vof([0.0]), 1.0)
filter.correct(@spec.vof([2.0]))
assert_eq(@spec.vlen(filter.state()), 1)
```

## Packages

Every package can be imported on its own (`"moonbitstack/moonmcl/control"`,
`"moonbitstack/moonmcl/planning"`, …) or through the root facade under any
alias. The examples use `mctl`.

### `spec`

The eight open traits (`Model`, `Controller`, `Estimator`, `Trajectory`,
`Kinematics`, `Space`, `Validity`, `Planner`), `Sample` (position, velocity,
acceleration, jerk), `Budget`, `StateSpace`, `Dynamics`, `Discretize`,
`Integrator`, thin `@moonvec.NDArray` helpers (`vof`, `vget`, `vset`, `vlen`,
`mof`, `mget`, `mset`, `meye`, `mzeros`, `mmul`, `mtrans`, `mapply`), and
one-line delegations to `@moonvec/linalg` (`msolve`, `minv`, `mdet`, `mexpm`,
`mqr`, `mcholesky`, `meigh`, `mschur`, `msolve_lyapunov`, `msvd`).

Errors are one type, `Refused`, with a variant per kind of failure: `Dimension`,
`Empty`, `Singular(at~)`, `NotPositiveDefinite(at~)`, `Gain(got~)`,
`Range(got~, low~, high~)`, `Exceeded(limit~, got~)` and `Unreachable`.

`StateSpace` is a linear plant: `continuous(a~, b~, c~, d~)` or
`discrete(a~, b~, c~, d~, dt~)`, and `discretize(dt~, discretize~ = Zoh)` turns
the first into the second by zero-order hold — the input held over the period,
which is what a digital controller actually does. `Dynamics` is a nonlinear
plant from two functions and an integrator (`Euler`, `Midpoint`, `Rk4`, the
preset). Both implement `Model`.

### `control`

| Item | What it does |
|:--|:--|
| `Pid`, `PidConfig`, `pid_gains`, `pid_config` | conditional and back-calculation anti-windup, setpoint weighting, derivative on the measurement, a first-order filter on it |
| `Feedforward`, `FeedforwardRunner` | velocity and acceleration feedforward, on a sample or on a reference sequence |
| `Cascade`, `Saturating`, `RateLimited` | combinators over `&Controller` |
| `dare`, `Riccati`, `lqr`, `Lqr` | the discrete Riccati equation and the infinite-horizon gain |
| `integral_lqr`, `IntegralLqr` | the gain with an integrator on the output error |
| `ilqr`, `IlqrConfig` | iterative LQR over any `Model` |
| `Mpc`, `MpcConfig`, `box_qp`, `solve_mpc_qp`, `solve_linear_mpc_lp`, `QpConfig` | receding-horizon control delegating to `@moonopt/qp` (`solve_qp_prox`) and `@moonopt/simplex` |
| `bode`, `nyquist`, `margin`, `controllability_gramian`, `observability_gramian`, `GainScheduled` | classical frequency-domain response, stability margins, Lyapunov Gramians (`@moonvec/linalg.solve_lyapunov`), and gain scheduling |
| `Pursuit`, `Stanley` | pure pursuit and Stanley on a polyline |
| `ComputedTorque`, `Impedance` | model-based effort |
| `cbf_filter`, `CbfConfig` | the closest safe input to a nominal one |

```moonbit
import {
  "moonbitstack/moonmcl" @mctl,
  "moonbitstack/moonmcl/spec",
}

// Saturation, rate limiting and a cascade all take any controller.
let raw = @mctl.Pid::new(config=@mctl.pid_gains(kp=10.0))
let limited = @mctl.Saturating::new(inner=raw, output={ low: -1.0, high: 1.0 })
let command = limited.update(@spec.vof([1.0]), @spec.vof([0.0]), 0.1)
assert_eq(@spec.vget(command, 0), 1.0)
```

Box-constrained QPs delegate directly to `moonopt/qp::solve_qp_prox`; receding-horizon
L1 linear MPC delegates directly to `moonopt/simplex::solve_lp`.

### `estimation`

| Item | What it does |
|:--|:--|
| `Kalman` | the linear filter for a discrete `StateSpace`, Joseph form |
| `ExtendedKalman`, `UnscentedKalman`, `UnscentedConfig` | the same recursion over any `Model`, linearised or with sigma points |
| `ParticleFilter` | a cloud of hypotheses, weighted by the innovation and resampled when the effective size halves |
| `Complementary`, `AlphaBetaGamma` | the two single-axis trackers |
| `rts` | the Rauch-Tung-Striebel backward pass |
| `Se2Factor`, `solve_se2_graph`, `Se3Factor`, `solve_se3_graph` | SE(2)/SE(3) Lie-group pose-graph SLAM via `@moonmath/lie` with exact adjoint Jacobians |

### `trajectory`

| Item | What it does |
|:--|:--|
| `trapezoid` | accelerate, cruise, decelerate, in closed form |
| `scurve` | jerk-limited and time optimal from any boundary velocity and acceleration |
| `cubic`, `quintic` | polynomials from their boundary states |
| `cubic_spline` | natural cubic through time-stamped knots |
| `b_spline` | clamped B-spline, evaluated by de Boor |
| `Synced` | several axes on one clock |
| `PathBound`, `ToppraPoint`, `ToppraProfile`, `toppra` | time-optimal path parameterisation via backward-forward reachability sweep |

```moonbit
import {
  "moonbitstack/moonmcl" @mctl,
}

let fast = @mctl.trapezoid(distance=1.0, v_max=1.0, a_max=1.0)
let far = @mctl.trapezoid(distance=4.0, v_max=1.0, a_max=1.0)
let set = @mctl.Synced::new(axes=[fast, far])
let ends = set.sample_all(set.duration())
assert_eq((ends[0].position - 1.0).abs() < 1.0e-9, true)
```

### `planning`

| Item | What it does |
|:--|:--|
| `Rrt`, `RrtStar`, `RrtConnect`, `InformedRrtStar`, `BitStar` | sampling planners over any `Space` and `Validity` |
| `chomp` | covariant gradient trajectory smoother over signed-distance obstacle fields (Thomas tridiagonal `A^-1` preconditioning) |
| `Prm` | a roadmap built once and queried many times |
| `Dubins`, `DubinsPath`, `DubinsWord` | the forward-only car: six words, as a `Space` |
| `ReedsShepp`, `ReedsSheppPath`, `ReedsSheppSegment`, `ReedsSheppWord` | the reversing car: forty-eight words, as a `Space` |
| `DynamicWindow`, `PotentialField` | the two local planners |
| `grid_path`, `GridSearch`, `GridSpace` | the grid search of the graph package, and the grid as a `Space` |

Every planner carries a seeded generator, so a run replays exactly; `Budget`
bounds it in iterations and optionally in wall-clock seconds.

Both car models implement `Space`, so a sampling planner plans in the car's own
geometry: every edge of the tree is a drivable arc or line, and a reversing car
can back out of a corner a forward-only one cannot.

```moonbit
import {
  "moonbitstack/moonmcl" @mctl,
  "moonbitstack/moonmcl/spec",
}

let car = @mctl.ReedsShepp::new(turning_radius=1.0)
let start = @spec.vof([0.0, 0.0, 0.0])
let goal = @spec.vof([-1.0, 0.4, 0.0])
let path = car.path(start~, goal~)
let end = path.at(path.length)
assert_eq((@spec.vget(end, 0) - -1.0).abs() < 1.0e-9, true)
assert_eq((@spec.vget(end, 1) - 0.4).abs() < 1.0e-9, true)
assert_eq(path.length < @mctl.Dubins::new(turning_radius=1.0).path(start~, goal~).length, true)
```


### `kinematics`

| Item | What it does |
|:--|:--|
| `Differential` | two wheels to a body twist, and the exact arc for the pose |
| `Bicycle`, `Ackermann` | steering bases, with the inner and outer angles |
| `Mecanum`, `Omnidirectional` | wheels that push sideways; the inverse is the least-squares one |
| `PlanarArm` | an `n`-link chain with an analytic Jacobian and a damped-least-squares inverse |
| `Scara`, `Delta`, `Gantry` | the three structures |
| `Pose3` | SE(3) rigid-body transforms over `moonmath/f64` (`from_rpy`, `from_axis_angle`, `compose`, `inverse`, `interpolate`, `to_dual_quat`, `to_mat4`, `to_se3_mat`) |
| `DhParam`, `SpatialJoint`, `SpatialArm` | N-DoF spatial serial manipulators via SE(3) PoE and Craig modified DH, space Jacobian, manipulability, and LM damped least-squares IK |

### `dynamics`

| Item | What it does |
|:--|:--|
| `SpatialVec`, `SpatialMat`, `cross_m`, `cross_f`, `spatial_inertia` | 6D Plucker motion/force algebra in `[w; v]` ordering |
| `BodyLink`, `FeatherstoneModel` | `O(N)` recursive Newton-Euler (`rnea`), composite rigid-body inertia (`crba`), articulated-body forward dynamics (`aba`), and total mechanical `energy` |

```moonbit
import {
  "moonbitstack/moonmcl" @mctl,
  "moonbitstack/moonmath/f64" @f64,
}

let p = @mctl.Pose3::from_rpy(@f64.Vec3::new(1.0, 0.0, 0.0), 0.0, 0.0, @math.PI * 0.5)
let q = p.transform_point(@f64.Vec3::new(1.0, 0.0, 0.0))
assert_eq(q.approx(@f64.Vec3::new(1.0, 1.0, 0.0), eps=1.0e-12), true)
assert_eq(p.compose(p.inverse()).approx(@mctl.Pose3::identity()), true)
```

## Units and conventions

SI throughout: metres, seconds, radians. A plane pose is `(x, y, theta)` with
`theta` counter-clockwise. A wheeled base's joint space is the wheel command and
its task space the body twist, because that is what a drive commands; integrating
the twist into a pose is a separate, explicit step (`Differential::advance`).

## Consistency

Each family with a mature reference replays it: the tables under
`scripts/vectors/` are produced by the scripts beside them, and `moon test` reads
them without the reference installed. Where a comparison needed a tolerance wider
than the last digits of a double, or where the two sides do not agree at all, it
is listed here.

- **The jerk-limited profile** matches the reference durations to nine digits on
  every replayed move, with the start and end accelerations folded into the first
  and last ramp. A move that would have to *reverse* mid-way — from 3 m/s to 1 m/s
  over half a metre, say — is refused: this profile is written for motion along
  one direction, and the reference solves the reversing case with a different
  structure. The refusal is part of the contract and is tested as such. A boundary
  acceleration that points against the move is carried into the first ramp, so a
  profile can begin with a short stretch of negative velocity — a few centimetres
  per second across the swept domain — before the move itself starts; that is the
  state it was handed rather than a reversal of the move.
- **Reeds-Shepp** matches the reference length, the number of cusps and the pose
  along the path. Two words of exactly equal length meet at the same place, so
  which of the two is reported can differ from the reference; both are shortest.
  A second, separately written implementation agrees on the length to `1e-9` over
  twenty-four poses of its own.
- **Dubins** matches the reference length and the pose along the path for all six
  words, and a second implementation agrees on the length to `1e-9` over
  twenty-four poses of its own.
- **The unscented filter** is compared at `1e-7` rather than `1e-9`: the reference
  takes the matrix square root by Cholesky and this library takes it by symmetric
  eigen decomposition, so the sigma points differ in the last digits. The linear
  and extended filters agree to `1e-9`. A second implementation, which spreads its
  sigma points at a different scale as well, is compared at `5e-3`: at a spread of
  `1e-3` the second-order term that separates the two vanishes, and at a spread of
  `1` it does not, so the loose tolerance is the one that compares the recursion
  rather than the tuning. A wrong weight is off by far more than that, which the
  mutation tests show. The linear filter and the backward pass are checked against
  the same second implementation at `1e-9`, where nothing separates the two.
- **The Riccati solution** is compared at `1e-8`: the reference solves the
  equation with a Schur decomposition and this library iterates the recursion to a
  fixed point.
- **Sampling plans** are compared by cost and feasibility, not point by point: two
  planners drawing from different generators find different routes of the same
  order of magnitude, and a route is judged by whether the map allows it.
- **Arm kinematics** are compared on the forward map exactly; the inverse is
  judged by where the solved angles put the tip, because a chain with more than
  two links has more than one set of angles for the same tip.
- **Dense linear algebra** matches the reference solve, inverse, determinant,
  Cholesky factor, symmetric eigenvalues and matrix exponential to `1e-9`. A QR
  factorisation is unique only up to the sign of each column, so both sides
  orient the columns the same way before comparing, at `1e-10`.
- **The default numerical Jacobians** are compared at `1e-8`. The reference
  differentiates by complex step, which is accurate to machine precision; the
  contracts use a central difference with a step of `1e-6`, so the difference is
  the truncation and cancellation error of that step.
- **Discretisation** matches the reference for all three rules to `1e-12` — the
  zero-order hold, the trapezoidal rule and forward Euler — on plants from a
  double integrator to a three-state chain and random matrices whose spectrum sits
  in the left half plane. The hold is the one that matters downstream, and it is
  the matrix exponential of the augmented plant, so the comparison covers both the
  augmentation and `expm`.
- **The backward smoothing pass** is replayed against the reference on its own
  forward record: the filtered means, covariances and transitions are the ones the
  reference held, and only the smoothed output is compared, at `1e-9`. That
  separates a smoother that disagrees from a filter that does. A second
  implementation, given the same record, agrees at `1e-9` as well.

## Licence

Apache-2.0.
