// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Tests for ESKF, IMU preintegration, sparse iSAM2, TEASER++/ICP,
// OccupancyGrid2D, EsdfMap, RLS, and MultiTargetTracker.

///|
test "imu preintegrator bias Jacobian correction matches re-integration" {
  let bg0 = (0.01, -0.02, 0.005)
  let ba0 = (0.02, 0.01, -0.03)
  let dbg = (0.002, -0.001, 0.0015)
  let dba = (-0.005, 0.004, 0.002)
  let bg1 = (bg0.0 + dbg.0, bg0.1 + dbg.1, bg0.2 + dbg.2)
  let ba1 = (ba0.0 + dba.0, ba0.1 + dba.1, ba0.2 + dba.2)
  let pre0 = @estimation.ImuPreintegrator::new(bg=bg0, ba=ba0)
  let pre1 = @estimation.ImuPreintegrator::new(bg=bg1, ba=ba1)
  let dt = 0.01
  for i in 0..<25 {
    let t = i.to_double() * dt
    let gyro = (0.1 * @math.sin(t), -0.05 * @math.cos(t), 0.2)
    let accel = (0.5, -0.3, 0.8)
    pre0.integrate(gyro, accel, dt)
    pre1.integrate(gyro, accel, dt)
  }
  let (r_corr, v_corr, p_corr) = pre0.corrected(bg1, ba1)
  let (ex, ey, ez) = pre1.delta_r.inverse().compose(r_corr).log()
  let r_err = (ex * ex + ey * ey + ez * ez).sqrt()
  let dv_err = ((v_corr.0 - pre1.delta_v.0) * (v_corr.0 - pre1.delta_v.0) +
  (v_corr.1 - pre1.delta_v.1) * (v_corr.1 - pre1.delta_v.1) +
  (v_corr.2 - pre1.delta_v.2) * (v_corr.2 - pre1.delta_v.2)).sqrt()
  let dp_err = ((p_corr.0 - pre1.delta_p.0) * (p_corr.0 - pre1.delta_p.0) +
  (p_corr.1 - pre1.delta_p.1) * (p_corr.1 - pre1.delta_p.1) +
  (p_corr.2 - pre1.delta_p.2) * (p_corr.2 - pre1.delta_p.2)).sqrt()
  assert_true(r_err < 1.0e-4)
  assert_true(dv_err < 1.0e-4)
  assert_true(dp_err < 1.0e-4)
}

///|
test "isam2 sparse loop closure corrects drifted odometry chain" {
  let poses = [
    @lie.Se2::exp(0.0, 0.0, 0.0),
    @lie.Se2::exp(1.1, 0.05, 0.0),
    @lie.Se2::exp(2.2, -0.05, 0.0),
    @lie.Se2::exp(3.4, 0.0, 0.0),
  ]
  let isam = @estimation.Isam2::new(poses)
  let step = @lie.Se2::exp(1.0, 0.0, 0.0)
  isam.add_factor({ from: 0, to: 1, measurement: step, weight: 1.0, })
  isam.add_factor({ from: 1, to: 2, measurement: step, weight: 1.0, })
  isam.add_factor({ from: 2, to: 3, measurement: step, weight: 1.0, })
  // Loop-closure anchors node 3 back to x=3.0
  isam.add_factor({
    from: 0,
    to: 3,
    measurement: @lie.Se2::exp(3.0, 0.0, 0.0),
    weight: 10.0,
  })
  let iters = isam.update()
  assert_true(iters > 0)
  let p3 = isam.estimate(3)
  assert_true((p3.tx - 3.0).abs() < 1.0e-2)
  assert_true(p3.ty.abs() < 1.0e-2)
  let cov = isam.marginal_covariance(3)
  assert_true(@spec.mget(cov, 0, 0) > 0.0)
}

///|
test "teaser_register recovers SE(3) pose under high outlier contamination" {
  let truth = @lie.Se3::new(@lie.So3::exp(0.2, -0.1, 0.35), 1.5, -0.8, 0.4)
  let inlier_pts = [
    (0.0, 0.0, 0.0),
    (1.0, 0.0, 0.0),
    (0.0, 1.2, 0.0),
    (0.0, 0.0, 0.9),
    (1.1, 0.8, 0.5),
    (-0.7, 0.6, 1.2),
  ]
  let src : Array[(Double, Double, Double)] = []
  let dst : Array[(Double, Double, Double)] = []
  for p in inlier_pts {
    src.push(p)
    dst.push(truth.act(p.0, p.1, p.2))
  }
  // Add 6 gross outliers (50% outlier ratio)
  for k in 0..<6 {
    let f = k.to_double()
    src.push((f * 0.7 - 2.0, f * 0.3 + 1.0, -f * 0.5))
    dst.push((f * 1.9 + 10.0, -f * 2.3 - 5.0, f * 1.1 + 7.0))
  }
  let res = @estimation.teaser_register(src, dst, noise_bound=0.02)
  assert_true(res.inliers.length() >= 6)
  assert_true((res.pose.tx - truth.tx).abs() < 1.0e-2)
  assert_true((res.pose.ty - truth.ty).abs() < 1.0e-2)
  assert_true((res.pose.tz - truth.tz).abs() < 1.0e-2)
}

///|
test "occupancy grid ray update and esdf octree bridge" {
  let grid = @estimation.OccupancyGrid2D::new(10, 10)
  grid.update_ray(0, 0, 5, 0)
  assert_true(grid.probability(5, 0) > 0.5)
  assert_true(grid.probability(2, 0) < 0.5)
  let esdf = @estimation.EsdfMap::new(10, 10, 10, voxel_size=0.5)
  esdf.add_obstacle(5, 5, 5)
  let d = esdf.distance(2.75, 2.75, 2.75)
  assert_true(d < 1.0e-6)
  let nav = esdf.to_octree_nav()
  assert_true(nav.is_cell_blocked(5, 5, 5))
  assert_false(nav.is_cell_blocked(0, 0, 0))
}

///|
test "rls converges to true linear parameters" {
  let rls = @estimation.Rls::new(2, forgetting=0.98, initial_cov=50.0)
  for i in 1..<=25 {
    let x = i.to_double() * 0.2
    let phi = @spec.vof([1.0, x])
    let y = 3.0 + 2.5 * x
    ignore(rls.update(phi, y))
  }
  let p = rls.params()
  assert_true((@spec.vget(p, 0) - 3.0).abs() < 1.0e-2)
  assert_true((@spec.vget(p, 1) - 2.5).abs() < 1.0e-2)
}

///|
test "multi_target_tracker maintains track identities across frames" {
  let tracker = @estimation.MultiTargetTracker::new(gate=1.5, max_misses=2)
  let t0 = tracker.step([(0.0, 0.0), (5.0, 5.0)], 0.1)
  assert_eq(t0.length(), 2)
  let id0 = t0[0].id
  let id1 = t0[1].id
  let t1 = tracker.step([(0.1, 0.0), (5.1, 5.0)], 0.1)
  assert_eq(t1.length(), 2)
  assert_eq(t1[0].id, id0)
  assert_eq(t1[1].id, id1)
}

///|
test "system_id identifies discrete ARX coefficients online" {
  let id = @estimation.SystemId::new(1, 1, forgetting=0.98, initial_cov=50.0)
  let mut y_prev = 0.0
  let mut u_prev = 0.0
  for i in 1..<=40 {
    let u = @math.sin(i.to_double() * 0.7) +
      0.5 * @math.cos(i.to_double() * 1.3)
    let y = 0.6 * y_prev + 1.2 * u_prev
    ignore(id.update(u, y))
    y_prev = y
    u_prev = u
  }
  let p = id.params()
  assert_true((@spec.vget(p, 0) - 0.6).abs() < 1.0e-2)
  assert_true((@spec.vget(p, 1) - 1.2).abs() < 1.0e-2)
}

///|
test "kld_sample_count stays clamped between min and max bounds" {
  assert_eq(
    @estimation.kld_sample_count(bins=1, min_samples=50, max_samples=500),
    50,
  )
  assert_eq(
    @estimation.kld_sample_count(bins=500, min_samples=50, max_samples=500),
    500,
  )
  let mid = @estimation.kld_sample_count(
    bins=5,
    min_samples=20,
    max_samples=2000,
  )
  assert_true(mid >= 20 && mid <= 2000)
}

///|
test "fixed_lag_smoother respects sliding window lag" {
  let fls = @estimation.FixedLagSmoother::new(lag=2, process=@spec.mof([[0.1]]))
  let f = @spec.mof([[1.0]])
  let mut last_len = 0
  for i in 0..<6 {
    let (xs, _ps) = fls.push(
      @spec.vof([i.to_double()]),
      @spec.mof([[0.5]]),
      transition=f,
    )
    last_len = xs.length()
  }
  assert_eq(last_len, 3)
}

///|
test "voxel_tsdf fuses signed distances and exports surface to esdf" {
  let tsdf = @estimation.VoxelTsdf::new(
    8,
    8,
    8,
    voxel_size=0.25,
    truncation=0.5,
  )
  tsdf.integrate(3, 3, 3, 0.02)
  tsdf.integrate(3, 3, 3, 0.04)
  match tsdf.get(3, 3, 3) {
    Some(d) => assert_true((d - 0.03).abs() < 1.0e-9)
    None => fail("expected fused TSDF voxel")
  }
  let esdf = tsdf.to_esdf()
  assert_true(esdf.distance(0.875, 0.875, 0.875) < 1.0e-6)
}

///|
test "occupancy_grid inflate marks neighboring cells occupied" {
  let grid = @estimation.OccupancyGrid2D::new(7, 7)
  grid.update_ray(0, 3, 3, 3)
  grid.update_ray(0, 3, 3, 3)
  let inflated = grid.inflate(1)
  assert_true(inflated.probability(3, 3) > 0.9)
  assert_true(inflated.probability(4, 3) > 0.9)
  assert_true(inflated.probability(3, 4) > 0.9)
  assert_true(inflated.probability(0, 0) < 0.6)
}

///|
test "solve_se2_graph_robust resists gross loop-closure outlier with dcs" {
  let step = @lie.Se2::exp(1.0, 0.0, 0.0)
  let poses = [
    @lie.Se2::exp(0.0, 0.0, 0.0),
    @lie.Se2::exp(1.0, 0.0, 0.0),
    @lie.Se2::exp(2.0, 0.0, 0.0),
  ]
  let factors : Array[@estimation.Se2Factor] = [
    { from: 0, to: 1, measurement: step, weight: 1.0, },
    { from: 1, to: 2, measurement: step, weight: 1.0, },
    { from: 0, to: 2, measurement: @lie.Se2::exp(20.0, 0.0, 0.0), weight: 1.0, },
  ]
  let solved = @estimation.solve_se2_graph_robust(
    poses,
    factors,
    kernel=@estimation.RobustKernel::Dcs(1.0),
  )
  assert_true((solved[2].tx - 2.0).abs() < 0.25)
}

///|
test "gicp recovers rigid SE(3) transform on planar point cloud" {
  let truth = @lie.Se3::new(@lie.So3::exp(0.05, -0.04, 0.08), 0.15, -0.1, 0.05)
  let src : Array[(Double, Double, Double)] = []
  let sn : Array[(Double, Double, Double)] = []
  let dst : Array[(Double, Double, Double)] = []
  let dn : Array[(Double, Double, Double)] = []
  for ix in 0..<4 {
    for iy in 0..<4 {
      let x = ix.to_double() * 0.5
      let y = iy.to_double() * 0.5
      let p = (x, y, 0.0)
      let n = (0.0, 0.0, 1.0)
      src.push(p)
      sn.push(n)
      dst.push(truth.act(p.0, p.1, p.2))
      dn.push(truth.rot.act(n.0, n.1, n.2))
    }
  }
  let est = @estimation.gicp(src, sn, dst, dn, max_iter=30)
  // Planar patch constrains z and tilt cleanly
  let p_est = est.act(0.75, 0.75, 0.0)
  let p_true = truth.act(0.75, 0.75, 0.0)
  let err_z = (p_est.2 - p_true.2).abs()
  assert_true(err_z < 0.02)
}
