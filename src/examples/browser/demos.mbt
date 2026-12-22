// The simulations the documentation page runs. Each function is one verb of the
// bridge; the page supplies the parameters and draws the columns.

///|
/// A PID servo on a first-order plant. The controller drives the plant model
/// `y' = (gain * u - y) / tau` and the response records the measurement and the
/// commanded output.
fn pid_trace(
  kp : Double,
  ki : Double,
  kd : Double,
  limit : Double,
  dt : Double,
  steps : Int32,
  setpoint : Double,
  gain : Double,
  tau : Double,
) -> String {
  let config = @mctl.pid_gains(kp=kp.abs(), ki=ki.abs(), kd=kd.abs()) catch {
    _ => @mctl.pid_config
  }
  let pid = @mctl.Pid::new(config={
    kp: config.kp,
    ki: config.ki,
    kd: config.kd,
    weight_p: config.weight_p,
    weight_d: config.weight_d,
    derivative_on_measurement: true,
    anti_windup: config.anti_windup,
    tracking_time: config.tracking_time,
    filter: config.filter,
    output: { low: -limit, high: limit, },
  })
  let rows : Array[String] = []
  let mut y = 0.0
  let mut t = 0.0
  for _ in 0..<steps {
    let u = pid.command(reference=setpoint, measurement=y, dt~)
    if tau > 0.0 {
      y = y + dt * (gain * u - y) / tau
    }
    t = t + dt
    rows.push(record([t, y, u]))
  }
  table(rows)
}

///|
/// A rest-to-rest move under the jerk-limited profile, sampled evenly over the
/// whole move so the page can draw position, velocity and acceleration.
fn scurve_trace(
  distance : Double,
  v_max : Double,
  a_max : Double,
  j_max : Double,
  samples : Int32,
) -> String {
  let profile = @mctl.scurve(distance~, v_max~, a_max~, j_max~) catch {
    _ => return "ERR impossible"
  }
  let rows : Array[String] = []
  let count = if samples < 2 { 2 } else { samples }
  let total = profile.duration()
  for i in 0..<count {
    let t = total * i.to_double() / (count - 1).to_double()
    let sample = profile.sample(t)
    rows.push(
      record([t, sample.position, sample.velocity, sample.acceleration]),
    )
  }
  table(rows)
}

///|
/// A shortest path across the grid. `blocked` holds the cells the page has
/// walled off; the answer is the sequence of cell indices from start to goal.
fn plan_trace(
  lines : Int32,
  columns : Int32,
  blocked : Array[Int32],
  start : Int32,
  goal : Int32,
  algorithm : Int32,
) -> String {
  // The page numbers its cells with the column count as the width.
  let grid = @grid.Grid::new(columns, lines)
  for cell in blocked {
    grid.block(grid.x(cell), grid.y(cell))
  }
  let search = if algorithm == 1 {
    @mctl.GridSearch::Dijkstra
  } else if algorithm == 2 {
    @mctl.GridSearch::Jps
  } else if algorithm == 3 {
    @mctl.GridSearch::ThetaStar
  } else {
    @mctl.GridSearch::AStar
  }
  try {
    let path = @mctl.grid_path(grid, start~, goal~, search~)
    table(path.map(fn(cell) { cell.to_string() }))
  } catch {
    _ => "-"
  }
}

///|
/// A Kalman filter following a constant through noisy measurements. The noise
/// of the process and of the sensor are the page's two knobs, and the columns
/// are the truth, the measurement, the estimate and the standard deviation the
/// filter believes.
fn kf_trace(q : Double, r : Double, dt : Double, steps : Int32) -> String {
  let model = @mctl.StateSpace::discrete(
    a=@spec.mof([[1.0]]),
    b=@spec.mof([[0.0]]),
    c=@spec.mof([[1.0]]),
    d=@spec.mzeros(1, 1),
    dt=if dt > 0.0 { dt } else { 0.1 },
  ) catch {
    _ => return "ERR refused"
  }
  let filter = @mctl.Kalman::new(
    model~,
    process=@spec.mof([[q]]),
    measurement=@spec.mof([[r]]),
    state=@spec.vof([0.0]),
    covariance=@spec.mof([[1.0]]),
  ) catch {
    _ => return "ERR refused"
  }
  let truth = 2.0
  let rows : Array[String] = []
  let mut t = 0.0
  for k in 0..<steps {
    try {
      filter.predict(@spec.vof([0.0]), dt)
      let measured = truth +
        0.9 * @math.sin(k.to_double() * 1.7) +
        0.35 * @math.cos(k.to_double() * 0.6)
      filter.correct(@spec.vof([measured]))
      let variance = @spec.mget(filter.covariance(), 0, 0)
      t = t + dt
      rows.push(
        record([
          t,
          truth,
          measured,
          @spec.vget(filter.state(), 0),
          variance.sqrt(),
        ]),
      )
    } catch {
      _ => ()
    }
  }
  table(rows)
}

///|
/// A differential drive: straight, then a turn, then straight again. Both the
/// inverse and the forward kinematics run every tick, so the recorded pose is
/// the one the wheels would actually produce.
fn drive_trace(
  track : Double,
  speed : Double,
  turn : Double,
  dt : Double,
  steps : Int32,
) -> String {
  let base = @mctl.Differential::new(wheel_radius=0.1, track~) catch {
    _ => return "ERR refused"
  }
  let rows : Array[String] = []
  let mut pose = @spec.vof([0.0, 0.0, 0.0])
  let mut t = 0.0
  for k in 0..<steps {
    let third = steps / 3
    let rotation = if k < third || k >= 2 * third { 0.0 } else { turn }
    let twist = @spec.vof([speed, rotation])
    let (wheels, body) = try {
      let speeds = base.inverse(twist)
      (speeds, base.forward(speeds))
    } catch {
      _ => return table(rows)
    }
    pose = base.advance(pose~, twist=body, dt~)
    t = t + dt
    rows.push(
      record([
        t,
        @spec.vget(pose, 0),
        @spec.vget(pose, 1),
        @spec.vget(pose, 2),
        @spec.vget(wheels, 0),
        @spec.vget(wheels, 1),
      ]),
    )
  }
  table(rows)
}

///|
/// The double integrator the modern-control demos drive, discretised at `dt`.
fn integrator(dt : Double) -> (@vec.NDArray, @vec.NDArray) {
  (@spec.mof([[1.0, dt], [0.0, 1.0]]), @spec.mof([[dt * dt / 2.0], [dt]]))
}

///|
/// Receding-horizon control of the double integrator, regulated to the origin.
/// The recorded control is the first element of each plan.
fn mpc_trace(
  x0 : Double,
  v0 : Double,
  horizon : Int32,
  steps : Int32,
  q : Double,
  r : Double,
) -> String {
  let dt = 0.2
  let (a, b) = integrator(dt)
  let model = @mctl.StateSpace::discrete(
    a~,
    b~,
    c=@spec.meye(2),
    d=@spec.mzeros(2, 1),
    dt~,
  ) catch {
    _ => return "ERR refused"
  }
  let controller = @mctl.Mpc::new(
    model~,
    state_weight=@spec.mof([[q, 0.0], [0.0, q]]),
    input_weight=@spec.mof([[r]]),
    config={
      horizon: if horizon < 2 {
        2
      } else if horizon > 60 {
        60
      } else {
        horizon
      },
      iterations: 400,
      penalty: 2.0,
      input: { low: -4.0, high: 4.0, },
      rate: { low: -50.0, high: 50.0, },
    },
  ) catch {
    _ => return "ERR refused"
  }
  let rows : Array[String] = []
  let mut x = @spec.vof([x0, v0])
  let mut t = 0.0
  for _ in 0..<steps {
    let command = controller.control(state=x, target=@spec.vzeros(2)) catch {
      _ => return table(rows)
    }
    let force = @spec.vget(command, 0)
    let next = @spec.vadd(
      @spec.mapply(a, x),
      @spec.mapply(b, @spec.vof([force])),
    )
    t = t + dt
    rows.push(record([t, @spec.vget(x, 0), @spec.vget(x, 1), force]))
    x = next
  }
  table(rows)
}

///|
/// The same double integrator under the infinite-horizon gain, for comparison
/// with the receding-horizon run.
fn lqr_trace(
  x0 : Double,
  v0 : Double,
  steps : Int32,
  q : Double,
  r : Double,
) -> String {
  let dt = 0.2
  let (a, b) = integrator(dt)
  let regulator = @mctl.lqr(
    a~,
    b~,
    q=@spec.mof([[q, 0.0], [0.0, q]]),
    r=@spec.mof([[r]]),
  ) catch {
    _ => return "ERR refused"
  }
  let gain = regulator.gain()
  let rows : Array[String] = []
  let mut x = @spec.vof([x0, v0])
  let mut t = 0.0
  for _ in 0..<steps {
    let force = -@spec.vget(@spec.mapply(gain, x), 0)
    let next = @spec.vadd(
      @spec.mapply(a, x),
      @spec.mapply(b, @spec.vof([force])),
    )
    t = t + dt
    rows.push(record([t, @spec.vget(x, 0), @spec.vget(x, 1), force]))
    x = next
  }
  table(rows)
}

///|
/// Fold an angle into (-pi, pi] so a heading error never wraps past half a turn.
fn wrap_angle(angle : Double) -> Double {
  @math.atan2(@math.sin(angle), @math.cos(angle))
}

///|
/// The lateral error of a point against a circle of radius `radius` centred at
/// `(0, radius)`, which is the path the two followers converge on.
fn circle_error(x : Double, y : Double, radius : Double) -> Double {
  let dx = x
  let dy = y - radius
  (@math.hypot(dx, dy) - radius).abs()
}

///|
/// The circle the followers trace, as a polyline the follower contracts walk.
fn circle_path(radius : Double) -> Array[@vec.NDArray] {
  let samples = 360
  let points = Array::make(samples + 1, @spec.vof([0.0, 0.0]))
  for i in 0..<=samples {
    let angle = i.to_double() / samples.to_double() * 6.283185307179586
    points[i] = @spec.vof([
      radius * @math.sin(angle),
      radius - radius * @math.cos(angle),
    ])
  }
  points
}

///|
/// Pure pursuit and Stanley on the same circular path, from the same offset
/// start. Both take the wheelbase, the speed and the lookahead distance; the
/// columns are the two trajectories and their lateral errors.
fn follow_trace(
  wheelbase : Double,
  speed : Double,
  dt : Double,
  steps : Int32,
  lookahead : Double,
) -> String {
  let radius = 8.0
  let path = circle_path(radius)
  let pursuit = @mctl.Pursuit::{ lookahead, wheelbase, }
  let stanley = @mctl.Stanley::{
    gain: 1.4,
    wheelbase,
    soft: if speed > 0.1 {
      speed
    } else {
      0.1
    },
  }
  let rows : Array[String] = []
  let mut pp = @spec.vof([0.0, 0.0, 0.0])
  let mut st = @spec.vof([-0.9, -1.6, 0.0])
  let mut t = 0.0
  for _ in 0..<steps {
    let steer = pursuit.steering(pose=pp, path~) catch { _ => 0.0 }
    pp = @spec.vof([
      @spec.vget(pp, 0) + speed * @math.cos(@spec.vget(pp, 2)) * dt,
      @spec.vget(pp, 1) + speed * @math.sin(@spec.vget(pp, 2)) * dt,
      @spec.vget(pp, 2) + speed * @math.tan(steer) / wheelbase * dt,
    ])
    let law = stanley.steering(pose=st, path~) catch { _ => 0.0 }
    st = @spec.vof([
      @spec.vget(st, 0) + speed * @math.cos(@spec.vget(st, 2)) * dt,
      @spec.vget(st, 1) + speed * @math.sin(@spec.vget(st, 2)) * dt,
      @spec.vget(st, 2) + speed * @math.tan(wrap_angle(law)) / wheelbase * dt,
    ])
    t = t + dt
    rows.push(
      record([
        t,
        @spec.vget(pp, 0),
        @spec.vget(pp, 1),
        circle_error(@spec.vget(pp, 0), @spec.vget(pp, 1), radius),
        @spec.vget(st, 0),
        @spec.vget(st, 1),
        circle_error(@spec.vget(st, 0), @spec.vget(st, 1), radius),
      ]),
    )
  }
  table(rows)
}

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
