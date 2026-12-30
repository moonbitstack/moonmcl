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
