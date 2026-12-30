// Differential-drive rover demo planned on the grid with A* and steered by pure pursuit.

///|
/// A differential-drive rover planned on the grid with A* and steered along the
/// resulting waypoints by pure pursuit. Each row records `t,x,z,theta,v,w`.
fn rover_trace(
  lines : Int32,
  columns : Int32,
  blocked : Array[Int32],
  start : Int32,
  goal : Int32,
  wheelbase : Double,
  speed : Double,
  lookahead : Double,
  dt : Double,
  steps : Int32,
) -> String {
  let grid = @grid.Grid::new(columns, lines)
  for cell in blocked {
    grid.block(grid.x(cell), grid.y(cell))
  }
  let cells = @mctl.grid_path(grid, start~, goal~, search=AStar) catch {
    _ => return "-"
  }
  if cells.length() < 2 {
    return "-"
  }
  let half_w = columns.to_double() / 2.0
  let half_d = lines.to_double() / 2.0
  let path : Array[@vec.NDArray] = cells.map(fn(cell) {
    let col = grid.x(cell).to_double()
    let row = grid.y(cell).to_double()
    @spec.vof([-half_w + col + 0.5, -half_d + row + 0.5])
  })
  let pursuit = @mctl.Pursuit::{
    lookahead: if lookahead > 0.1 {
      lookahead
    } else {
      1.0
    },
    wheelbase: if wheelbase > 0.1 {
      wheelbase
    } else {
      0.9
    },
  }
  let step_dt = if dt > 0.001 { dt } else { 0.05 }
  let max_steps = if steps > 0 { steps } else { 420 }
  let mut x = @spec.vget(path[0], 0)
  let mut z = @spec.vget(path[0], 1)
  let mut theta = @math.atan2(
    @spec.vget(path[1], 1) - z,
    @spec.vget(path[1], 0) - x,
  )
  let gx = @spec.vget(path[path.length() - 1], 0)
  let gz = @spec.vget(path[path.length() - 1], 1)
  let rows : Array[String] = []
  let mut t = 0.0
  rows.push(record([t, x, z, theta, 0.0, 0.0]))
  for _ in 0..<max_steps {
    let dist_goal = ((gx - x) * (gx - x) + (gz - z) * (gz - z)).sqrt()
    if dist_goal < 0.18 {
      break
    }
    let pose = @spec.vof([x, z, theta])
    let steer = pursuit.steering(pose~, path~) catch { _ => 0.0 }
    let v = if dist_goal < 0.7 {
      speed * (dist_goal / 0.7).max(0.25)
    } else {
      speed
    }
    let w = v * @math.tan(steer) / pursuit.wheelbase
    x = x + v * @math.cos(theta) * step_dt
    z = z + v * @math.sin(theta) * step_dt
    theta = wrap_angle(theta + w * step_dt)
    t = t + step_dt
    rows.push(record([t, x, z, theta, v, w]))
  }
  table(rows)
}
