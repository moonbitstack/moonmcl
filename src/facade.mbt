// The facade, package by package. Every dense vector and matrix uses
// `@moonvec.NDArray`; decompositions delegate to `@moonvec/linalg`; rigid-body
// poses use `@moonmath/lie`; MPC QP delegates to `@moonopt/qp`.

// --- spec & NDArray helpers ------------------------------------------------

///|
pub using @spec {type Sample}

///|
pub using @spec {type Budget}

///|
pub using @spec {type StateSpace}

///|
pub using @spec {type Dynamics}

///|
pub using @spec {type Discretize}

///|
pub using @spec {type Integrator}

///|
pub using @spec {type Refused}

///|
pub using @spec {type MclConfig}

///|
pub using @spec {
  jacobian_step,
  motion_samples,
  budget,
  vzeros,
  vof,
  vget,
  vset,
  vlen,
  vadd,
  vsub,
  vscale,
  vdot,
  vnorm,
  vdist,
  vlerp,
  vapprox,
  vto_string,
  vclone,
  mzeros,
  meye,
  mof,
  mrows,
  mcols,
  mget,
  mset,
  madd,
  msub,
  mmul,
  mscale,
  mtrans,
  mapply,
  mapprox,
  msolve,
  msolve_vec,
  mcholesky,
  mcholesky_solve,
  minv,
  mdet,
  mexpm,
  mqr,
  meigh,
  mschur,
  msolve_lyapunov,
  msvd,
  mnorm,
}

// --- control --------------------------------------------------------------

///|
pub using @control {type Pid}

///|
pub using @control {type PidConfig}

///|
pub using @control {type AntiWindup}

///|
pub using @control {type Output}

///|
pub using @control {type Feedforward}

///|
pub using @control {type FeedforwardRunner}

///|
pub using @control {type Cascade}

///|
pub using @control {type Saturating}

///|
pub using @control {type RateLimited}

///|
pub using @control {type Riccati}

///|
pub using @control {type Lqr}

///|
pub using @control {type IntegralLqr}

///|
pub using @control {type IlqrConfig}

///|
pub using @control {type Mpc}

///|
pub using @control {type MpcConfig}

///|
pub using @control {type QpConfig}

///|
pub using @control {type Pursuit}

///|
pub using @control {type Stanley}

///|
pub using @control {type ComputedTorque}

///|
pub using @control {type Impedance}

///|
pub using @control {type CartesianImpedance}

///|
pub using @control {type CbfConfig}

///|
pub using @control {type CbfConstraint}

///|
pub using @control {type Nmpc}

///|
pub using @control {type NmpcConfig}

///|
pub using @control {type FreqPoint}

///|
pub using @control {type Margin}

///|
pub using @control {type GainScheduled}

///|
pub using @control {
  pid_config,
  pid_gains,
  output_unbounded,
  feedforward,
  care,
  dare,
  lqr,
  integral_lqr,
  ilqr_config,
  ilqr,
  mpc_config,
  nmpc_config,
  qp_config,
  box_qp,
  solve_mpc_qp,
  solve_linear_mpc_lp,
  pursuit,
  stanley,
  cbf_config,
  cbf_filter,
  hocbf_clf_filter,
  hocbf_constraint_rd2,
  bode,
  nyquist,
  margin,
  controllability_gramian,
  observability_gramian,
}

// --- estimation -----------------------------------------------------------

///|
pub using @estimation {type Kalman}

///|
pub using @estimation {type ExtendedKalman}

///|
pub using @estimation {type UnscentedKalman}

///|
pub using @estimation {type UnscentedConfig}

///|
pub using @estimation {type ParticleFilter}

///|
pub using @estimation {type Amcl}

///|
pub using @estimation {type FixedLagSmoother}

///|
pub using @estimation {type Complementary}

///|
pub using @estimation {type AlphaBetaGamma}

///|
pub using @estimation {type Se2Factor}

///|
pub using @estimation {type Se3Factor}

///|
pub using @estimation {type SrUkf}

///|
pub using @estimation {type Rls}

///|
pub using @estimation {type SystemId}

///|
pub using @estimation {type Track}

///|
pub using @estimation {type MultiTargetTracker}

///|
pub using @estimation {type ImuPreintegrator}

///|
pub using @estimation {type Eskf}

///|
pub using @estimation {type IsamConfig}

///|
pub using @estimation {type RobustKernel}

///|
pub using @estimation {type Isam2}

///|
pub using @estimation {type TeaserResult}

///|
pub using @estimation {type OccupancyGrid2D}

///|
pub using @estimation {type EsdfMap}

///|
pub using @estimation {type VoxelTsdf}

///|
pub using @estimation {
  unscented_config,
  isam_config,
  rts,
  kld_sample_count,
  solve_se2_graph,
  solve_se2_graph_robust,
  solve_se3_graph,
  solve_se3_graph_robust,
  teaser_register,
  icp_point_to_plane,
  gicp,
}

// --- trajectory -----------------------------------------------------------

///|
pub using @trajectory {type Trapezoid}

///|
pub using @trajectory {type Scurve}

///|
pub using @trajectory {type Polynomial}

///|
pub using @trajectory {type CubicSpline}

///|
pub using @trajectory {type BSpline}

///|
pub using @trajectory {type Synced}

///|
pub using @trajectory {type PathBound}

///|
pub using @trajectory {type ToppraPoint}

///|
pub using @trajectory {type ToppraProfile}

///|
pub using @trajectory {type ToppraTrajectory}

///|
pub using @trajectory {type MincoTrajectory}

///|
pub using @trajectory {
  trapezoid,
  scurve,
  cubic,
  quintic,
  cubic_spline,
  b_spline,
  toppra,
  corridor_minco,
}

// --- planning -------------------------------------------------------------

///|
pub using @planning {type GridSpace}

///|
pub using @planning {type GridSearch}

///|
pub using @planning {type Dubins}

///|
pub using @planning {type DubinsWord}

///|
pub using @planning {type DubinsPath}

///|
pub using @planning {type ReedsShepp}

///|
pub using @planning {type ReedsSheppWord}

///|
pub using @planning {type ReedsSheppSegment}

///|
pub using @planning {type ReedsSheppPath}

///|
pub using @planning {type Clothoid}

///|
pub using @planning {type Rrt}

///|
pub using @planning {type RrtConnect}

///|
pub using @planning {type RrtStar}

///|
pub using @planning {type InformedRrtStar}

///|
pub using @planning {type BitStar}

///|
pub using @planning {type Prm}

///|
pub using @planning {type DynamicWindow}

///|
pub using @planning {type PotentialField}

///|
pub using @planning {grid_path, chomp}

// --- kinematics -----------------------------------------------------------

///|
pub using @kinematics {type Differential}

///|
pub using @kinematics {type Bicycle}

///|
pub using @kinematics {type Ackermann}

///|
pub using @kinematics {type Mecanum}

///|
pub using @kinematics {type Omnidirectional}

///|
pub using @kinematics {type PlanarArm}

///|
pub using @kinematics {type Scara}

///|
pub using @kinematics {type Delta}

///|
pub using @kinematics {type Gantry}

///|
pub using @kinematics {type Pose3}

///|
pub using @kinematics {type DhParam}

///|
pub using @kinematics {type SpatialJoint}

///|
pub using @kinematics {type SpatialArm}

///|
pub using @kinematics {type WbikTask}

///|
pub using @kinematics {type WbikConfig}

///|
pub using @kinematics {type WbikIneq}

///|
pub using @kinematics {
  symbolic_jacobian_eval,
  so3_left_jac,
  so3_right_jac,
  so3_left_jac_inv,
  so3_right_jac_inv,
  se3_compose_jac,
  se3_inverse_jac,
  se3_act_jac,
  propagate_covariance,
  wbik_solve,
  wbik_solve_constrained,
  joint_limit_bounds,
}

// --- dynamics -------------------------------------------------------------

///|
pub using @dynamics {type SpatialVec}

///|
pub using @dynamics {type SpatialMat}

///|
pub using @dynamics {type BodyLink}

///|
pub using @dynamics {type FeatherstoneModel}

///|
pub using @dynamics {cross_m, cross_f, spatial_inertia}
