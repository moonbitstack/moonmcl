// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 2D log-odds `OccupancyGrid2D`, 3D spatially-hashed `VoxelTsdf` / `EsdfMap`,
// and zero-copy bridge to `@moonpath/octree.OctreeNav`.

///|
/// Clamps a log-odds value to `[low, high]` preventing numerical saturation.
fn clamp_log_odds(v : Double, low : Double, high : Double) -> Double {
  if v < low {
    low
  } else if v > high {
    high
  } else {
    v
  }
}

///|
/// 2D probabilistic occupancy grid using clamped Bresenham ray log-odds updates.
pub struct OccupancyGrid2D {
  width : Int32
  height : Int32
  resolution : Double
  l_min : Double
  l_max : Double
  l_occ : Double
  l_free : Double
  cells : Array[Double]
}

///|
/// Creates an empty 2D occupancy grid initialized to unknown log-odds `0.0`.
pub fn OccupancyGrid2D::new(
  width : Int32,
  height : Int32,
  resolution~ : Double = 0.05,
  l_min~ : Double = -4.0,
  l_max~ : Double = 4.0,
  l_occ~ : Double = 0.85,
  l_free~ : Double = -0.4,
) -> OccupancyGrid2D {
  {
    width,
    height,
    resolution,
    l_min,
    l_max,
    l_occ,
    l_free,
    cells: Array::make(width * height, 0.0),
  }
}

///|
/// Returns the occupancy probability `p = 1 / (1 + exp(-l))` at grid cell `(x, y)`.
pub fn OccupancyGrid2D::probability(
  self : OccupancyGrid2D,
  x : Int32,
  y : Int32,
) -> Double {
  if x < 0 || x >= self.width || y < 0 || y >= self.height {
    return 0.5
  }
  let l = self.cells[y * self.width + x]
  1.0 / (1.0 + @math.exp(-l))
}

///|
/// Updates cells along a Bresenham ray from `(x0, y0)` (sensor) to `(x1, y1)` (hit).
pub fn OccupancyGrid2D::update_ray(
  self : OccupancyGrid2D,
  x0 : Int32,
  y0 : Int32,
  x1 : Int32,
  y1 : Int32,
) -> Unit {
  let mut cx = x0
  let mut cy = y0
  let dx = (x1 - x0).abs()
  let dy = (y1 - y0).abs()
  let sx = if x0 < x1 { 1 } else { -1 }
  let sy = if y0 < y1 { 1 } else { -1 }
  let mut err = dx - dy
  while true {
    if cx >= 0 && cx < self.width && cy >= 0 && cy < self.height {
      let idx = cy * self.width + cx
      let delta = if cx == x1 && cy == y1 { self.l_occ } else { self.l_free }
      self.cells[idx] = clamp_log_odds(
        self.cells[idx] + delta,
        self.l_min,
        self.l_max,
      )
    }
    if cx == x1 && cy == y1 {
      break
    }
    let e2 = 2 * err
    if e2 > -dy {
      err = err - dy
      cx = cx + sx
    }
    if e2 < dx {
      err = err + dx
      cy = cy + sy
    }
  }
}

///|
/// Returns a new `OccupancyGrid2D` where every cell within `radius` cells
/// (Chebyshev/Euclidean disk) of an occupied cell (`probability >= threshold`)
/// is inflated to at least `l_max`.
pub fn OccupancyGrid2D::inflate(
  self : OccupancyGrid2D,
  radius : Int32,
  threshold~ : Double = 0.65,
) -> OccupancyGrid2D {
  let out = OccupancyGrid2D::new(
    self.width,
    self.height,
    resolution=self.resolution,
    l_min=self.l_min,
    l_max=self.l_max,
    l_occ=self.l_occ,
    l_free=self.l_free,
  )
  for i in 0..<self.cells.length() {
    out.cells[i] = self.cells[i]
  }
  if radius <= 0 {
    return out
  }
  let r2 = radius * radius
  for y in 0..<self.height {
    for x in 0..<self.width {
      if self.probability(x, y) >= threshold {
        for dy in -radius..<=radius {
          for dx in -radius..<=radius {
            if dx * dx + dy * dy <= r2 {
              let nx = x + dx
              let ny = y + dy
              if nx >= 0 && nx < self.width && ny >= 0 && ny < self.height {
                out.cells[ny * self.width + nx] = self.l_max
              }
            }
          }
        }
      }
    }
  }
  out
}

///|
/// 3D spatially-hashed Truncated Signed Distance Field (`VoxelTsdf`).
pub struct VoxelTsdf {
  voxel_size : Double
  truncation : Double
  max_weight : Double
  nx : Int32
  ny : Int32
  nz : Int32
  voxels : Map[(Int32, Int32, Int32), (Double, Double)]
}

///|
/// Creates an empty `VoxelTsdf` with voxel size `voxel_size` and truncation
/// distance `truncation`.
pub fn VoxelTsdf::new(
  nx : Int32,
  ny : Int32,
  nz : Int32,
  voxel_size~ : Double = 0.25,
  truncation~ : Double = 0.5,
  max_weight~ : Double = 100.0,
) -> VoxelTsdf {
  { voxel_size, truncation, max_weight, nx, ny, nz, voxels: Map([]), }
}

///|
/// Integrates a single signed distance measurement `sdf` at voxel `(ix, iy, iz)`
/// using running weighted averaging clamped to `[-truncation, truncation]`.
pub fn VoxelTsdf::integrate(
  self : VoxelTsdf,
  ix : Int32,
  iy : Int32,
  iz : Int32,
  sdf : Double,
  weight~ : Double = 1.0,
) -> Unit {
  if ix < 0 ||
    ix >= self.nx ||
    iy < 0 ||
    iy >= self.ny ||
    iz < 0 ||
    iz >= self.nz {
    return
  }
  if sdf < -self.truncation || weight <= 0.0 {
    return
  }
  let clamped = if sdf > self.truncation { self.truncation } else { sdf }
  let key = (ix, iy, iz)
  match self.voxels.get(key) {
    None => self.voxels.set(key, (clamped, weight))
    Some((old_d, old_w)) => {
      let nw = old_w + weight
      let nd = (old_w * old_d + weight * clamped) / nw
      let w_cap = if nw > self.max_weight { self.max_weight } else { nw }
      self.voxels.set(key, (nd, w_cap))
    }
  }
}

///|
/// Queries the fused TSDF value at voxel `(ix, iy, iz)`, if observed.
pub fn VoxelTsdf::get(
  self : VoxelTsdf,
  ix : Int32,
  iy : Int32,
  iz : Int32,
) -> Double? {
  match self.voxels.get((ix, iy, iz)) {
    Some((d, _)) => Some(d)
    None => None
  }
}

///|
/// Extracts surface obstacle voxels (`|tsdf| <= band`) into an `EsdfMap`.
pub fn VoxelTsdf::to_esdf(self : VoxelTsdf, band~ : Double = 0.0) -> EsdfMap {
  let th = if band > 0.0 { band } else { 0.5 * self.voxel_size }
  let esdf = EsdfMap::new(self.nx, self.ny, self.nz, voxel_size=self.voxel_size)
  for k, v in self.voxels {
    if v.0.abs() <= th {
      esdf.add_obstacle(k.0, k.1, k.2)
    }
  }
  esdf
}

///|
/// 3D spatially-hashed Euclidean Signed Distance Field (`EsdfMap`) backed by
/// obstacle voxel coordinates and convertible to `@moonpath/octree.OctreeNav`.
pub struct EsdfMap {
  voxel_size : Double
  nx : Int32
  ny : Int32
  nz : Int32
  obstacles : Array[(Int32, Int32, Int32)]
}

///|
/// Creates an empty 3D `EsdfMap` with voxel edge length `voxel_size`.
pub fn EsdfMap::new(
  nx : Int32,
  ny : Int32,
  nz : Int32,
  voxel_size~ : Double = 0.25,
) -> EsdfMap {
  { voxel_size, nx, ny, nz, obstacles: [], }
}

///|
/// Marks voxel `(ix, iy, iz)` as occupied.
pub fn EsdfMap::add_obstacle(
  self : EsdfMap,
  ix : Int32,
  iy : Int32,
  iz : Int32,
) -> Unit {
  if ix >= 0 &&
    ix < self.nx &&
    iy >= 0 &&
    iy < self.ny &&
    iz >= 0 &&
    iz < self.nz {
    self.obstacles.push((ix, iy, iz))
  }
}

///|
/// Computes the Euclidean distance from world point `(x, y, z)` to the nearest
/// occupied obstacle voxel centre.
pub fn EsdfMap::distance(
  self : EsdfMap,
  x : Double,
  y : Double,
  z : Double,
) -> Double {
  if self.obstacles.length() == 0 {
    return 1.0e9
  }
  let mut best_sq = 1.0e30
  let vs = self.voxel_size
  for obs in self.obstacles {
    let ox = (obs.0.to_double() + 0.5) * vs
    let oy = (obs.1.to_double() + 0.5) * vs
    let oz = (obs.2.to_double() + 0.5) * vs
    let dx = x - ox
    let dy = y - oy
    let dz = z - oz
    let d2 = dx * dx + dy * dy + dz * dz
    if d2 < best_sq {
      best_sq = d2
    }
  }
  best_sq.sqrt()
}

///|
/// Computes the central-difference ESDF gradient `(gx, gy, gz)` pointing away
/// from the nearest obstacle (suitable for CHOMP / trajectory smoothing).
pub fn EsdfMap::gradient(
  self : EsdfMap,
  x : Double,
  y : Double,
  z : Double,
) -> (Double, Double, Double) {
  let eps = 0.5 * self.voxel_size
  let gx = (self.distance(x + eps, y, z) - self.distance(x - eps, y, z)) /
    (2.0 * eps)
  let gy = (self.distance(x, y + eps, z) - self.distance(x, y - eps, z)) /
    (2.0 * eps)
  let gz = (self.distance(x, y, z + eps) - self.distance(x, y, z - eps)) /
    (2.0 * eps)
  (gx, gy, gz)
}

///|
/// Exports this `EsdfMap` directly into a `@moonpath/octree.OctreeNav` for
/// 3D safe-corridor planning (`find_corridor`).
pub fn EsdfMap::to_octree_nav(self : EsdfMap) -> @octree.OctreeNav {
  let origin = @moonmath.Vec3::new(0.0, 0.0, 0.0)
  let vs_f = Float::from_double(self.voxel_size)
  let nav = @octree.OctreeNav::new(origin, vs_f, self.nx, self.ny, self.nz)
  for obs in self.obstacles {
    let x0 = obs.0.to_double() * self.voxel_size
    let y0 = obs.1.to_double() * self.voxel_size
    let z0 = obs.2.to_double() * self.voxel_size
    let box = @octree.Aabb3::new(
      @moonmath.Vec3::new(
        Float::from_double(x0),
        Float::from_double(y0),
        Float::from_double(z0),
      ),
      @moonmath.Vec3::new(
        Float::from_double(x0 + self.voxel_size),
        Float::from_double(y0 + self.voxel_size),
        Float::from_double(z0 + self.voxel_size),
      ),
    )
    nav.add_obstacle(box)
  }
  nav
}
