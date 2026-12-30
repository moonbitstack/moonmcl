// Unit-radius Reeds-Shepp path formulas (8.1 through 8.11) and word layout
// table used by `ReedsShepp`.

///|
/// The half turn.
let rs_half_turn : Double = 3.141592653589793

///|
/// A full turn.
let rs_full_turn : Double = 6.283185307179586

///|
/// Fold an angle into `(-pi, pi]`.
fn rs_wrap(angle : Double) -> Double {
  let mut value = angle
  while value > rs_half_turn {
    value = value - rs_full_turn
  }
  while value < -rs_half_turn {
    value = value + rs_full_turn
  }
  value
}

///|
/// The polar coordinates of a point in the plane.
fn rs_polar(x : Double, y : Double) -> (Double, Double) {
  ((x * x + y * y).sqrt(), @math.atan2(y, x))
}

///|
/// True when every segment length is non-negative and finite.
fn rs_valid(params : (Double, Double, Double)) -> Bool {
  let (t, u, v) = params
  t >= 0.0 && u >= 0.0 && v >= 0.0 && t < 1.0e6 && u < 1.0e6 && v < 1.0e6
}

///|
/// Goal in the frame of the left circle centred at `(0, 1)`.
fn rs_left_frame(x : Double, y : Double, phi : Double) -> (Double, Double) {
  (x - @math.sin(phi), y + @math.cos(phi) - 1.0)
}

///|
/// Goal in the frame of the right circle centred at `(0, -1)`.
fn rs_right_frame(x : Double, y : Double, phi : Double) -> (Double, Double) {
  (x + @math.sin(phi), y - @math.cos(phi) - 1.0)
}

///|
/// Formula 8.1: curve, straight, curve, the two arcs turning the same way.
fn rs_csca(x : Double, y : Double, phi : Double) -> (Double, Double, Double)? {
  let (a, b) = rs_left_frame(x, y, phi)
  let (u, t) = rs_polar(a, b)
  let v = rs_wrap(phi - t)
  Some((t, u, v))
}

///|
/// Formula 8.2: curve, straight, curve, the two arcs turning opposite ways.
fn rs_cscb(x : Double, y : Double, phi : Double) -> (Double, Double, Double)? {
  let (a, b) = rs_right_frame(x, y, phi)
  let (r, theta) = rs_polar(a, b)
  if r < 2.0 {
    return None
  }
  let u = (r * r - 4.0).sqrt()
  let alpha = @math.atan2(2.0, u)
  let t = rs_wrap(theta + alpha)
  Some((t, u, rs_wrap(t - phi)))
}

///|
/// Formula 8.3: three arcs, a cusp between each pair.
fn rs_c_c_c(x : Double, y : Double, phi : Double) -> (Double, Double, Double)? {
  let (a, b) = rs_left_frame(x, y, phi)
  if a.abs() < 1.0e-12 && b.abs() < 1.0e-12 {
    return None
  }
  let (r, theta) = rs_polar(a, b)
  if r >= 4.0 {
    return None
  }
  let alpha = @math.acos(r / 4.0)
  let t = rs_wrap(rs_half_turn / 2.0 + alpha + theta)
  let u = rs_wrap(rs_half_turn - 2.0 * alpha)
  Some((t, u, rs_wrap(phi - t - u)))
}

///|
/// Formula 8.4, first case: curve with a cusp, then two arcs the same way.
fn rs_c_cc(x : Double, y : Double, phi : Double) -> (Double, Double, Double)? {
  let (a, b) = rs_left_frame(x, y, phi)
  if a.abs() < 1.0e-12 && b.abs() < 1.0e-12 {
    return None
  }
  let (r, theta) = rs_polar(a, b)
  if r > 4.0 {
    return None
  }
  let alpha = @math.acos(r / 4.0)
  let t = rs_wrap(rs_half_turn / 2.0 + alpha + theta)
  let u = rs_wrap(rs_half_turn - 2.0 * alpha)
  Some((t, u, rs_wrap(t + u - phi)))
}

///|
/// Formula 8.4, second case: two arcs the same way, then a curve.
fn rs_cc_c(x : Double, y : Double, phi : Double) -> (Double, Double, Double)? {
  let (a, b) = rs_left_frame(x, y, phi)
  if a.abs() < 1.0e-12 && b.abs() < 1.0e-12 {
    return None
  }
  let (r, theta) = rs_polar(a, b)
  if r > 4.0 {
    return None
  }
  let u = @math.acos((8.0 - r * r) / 8.0)
  let mut sin_u = @math.sin(u)
  if sin_u.abs() < 0.001 {
    sin_u = 0.0
  }
  if sin_u.abs() < 0.001 && r.abs() < 0.001 {
    return None
  }
  let alpha = @math.asin(2.0 * sin_u / r)
  let t = rs_wrap(rs_half_turn / 2.0 - alpha + theta)
  Some((t, u, rs_wrap(t - u - phi)))
}

///|
/// Formula 8.7: two arcs forward and two reversed.
fn rs_ccu_cuc(
  x : Double,
  y : Double,
  phi : Double,
) -> (Double, Double, Double)? {
  let (a, b) = rs_right_frame(x, y, phi)
  if a.abs() < 1.0e-12 && b.abs() < 1.0e-12 {
    return None
  }
  let (r, theta) = rs_polar(a, b)
  if r > 4.0 {
    return None
  }
  let alpha = if r > 2.0 {
    @math.acos((r / 2.0 - 1.0) / 2.0)
  } else {
    @math.acos((r / 2.0 + 1.0) / 2.0)
  }
  let t = if r > 2.0 {
    rs_wrap(rs_half_turn / 2.0 + theta - alpha)
  } else {
    rs_wrap(rs_half_turn / 2.0 + theta + alpha)
  }
  let u = if r > 2.0 { rs_wrap(rs_half_turn - alpha) } else { rs_wrap(alpha) }
  Some((t, u, rs_wrap(phi - t + 2.0 * u)))
}

///|
/// Formula 8.8: a curve, two arcs one way and one the other, then a curve.
fn rs_c_cucu_c(
  x : Double,
  y : Double,
  phi : Double,
) -> (Double, Double, Double)? {
  let (a, b) = rs_right_frame(x, y, phi)
  if a.abs() < 1.0e-12 && b.abs() < 1.0e-12 {
    return None
  }
  let (r, theta) = rs_polar(a, b)
  if r > 6.0 {
    return None
  }
  let ratio = (5.0 - r * r / 4.0) / 4.0
  if ratio < 0.0 || ratio > 1.0 {
    return None
  }
  let u = @math.acos(ratio)
  let alpha = @math.asin(2.0 * @math.sin(u) / r)
  let t = rs_wrap(rs_half_turn / 2.0 + theta + alpha)
  Some((t, u, rs_wrap(t - phi)))
}

///|
/// Formula 8.9, first case: curve, cusp, a half turn, straight, curve.
fn rs_c_c2sca(
  x : Double,
  y : Double,
  phi : Double,
) -> (Double, Double, Double)? {
  let (a, b) = rs_left_frame(x, y, phi)
  let (r, theta) = rs_polar(a, b)
  if r < 2.0 {
    return None
  }
  let u = (r * r - 4.0).sqrt() - 2.0
  if u < 0.0 {
    return None
  }
  let alpha = @math.atan2(2.0, u + 2.0)
  let t = rs_wrap(rs_half_turn / 2.0 + theta + alpha)
  Some((t, u, rs_wrap(t + rs_half_turn / 2.0 - phi)))
}

///|
/// Formula 8.9, second case: curve, cusp, a half turn, straight, curve opposite.
fn rs_c_c2scb(
  x : Double,
  y : Double,
  phi : Double,
) -> (Double, Double, Double)? {
  let (a, b) = rs_right_frame(x, y, phi)
  let (r, theta) = rs_polar(a, b)
  if r < 2.0 {
    return None
  }
  let t = rs_wrap(rs_half_turn / 2.0 + theta)
  let u = r - 2.0
  Some((t, u, rs_wrap(phi - t - rs_half_turn / 2.0)))
}

///|
/// Formula 8.9, third case: curve, straight, a half turn, curve with a cusp.
fn rs_csc2_ca(
  x : Double,
  y : Double,
  phi : Double,
) -> (Double, Double, Double)? {
  let (a, b) = rs_left_frame(x, y, phi)
  let (r, theta) = rs_polar(a, b)
  if r < 2.0 {
    return None
  }
  let u = (r * r - 4.0).sqrt() - 2.0
  if u < 0.0 {
    return None
  }
  let alpha = @math.atan2(u + 2.0, 2.0)
  let t = rs_wrap(rs_half_turn / 2.0 + theta - alpha)
  Some((t, u, rs_wrap(t - rs_half_turn / 2.0 - phi)))
}

///|
/// Formula 8.10, second case: curve, straight, a half turn, curve opposite.
fn rs_csc2_cb(
  x : Double,
  y : Double,
  phi : Double,
) -> (Double, Double, Double)? {
  let (a, b) = rs_right_frame(x, y, phi)
  let (r, theta) = rs_polar(a, b)
  if r < 2.0 {
    return None
  }
  let t = rs_wrap(theta)
  let u = r - 2.0
  Some((t, u, rs_wrap(-t - rs_half_turn / 2.0 + phi)))
}

///|
/// Formula 8.11: curve, cusp, a half turn, straight, a half turn, curve.
fn rs_c_c2sc2_c(
  x : Double,
  y : Double,
  phi : Double,
) -> (Double, Double, Double)? {
  let (a, b) = rs_right_frame(x, y, phi)
  let (r, theta) = rs_polar(a, b)
  if r < 4.0 {
    return None
  }
  let u = (r * r - 4.0).sqrt() - 4.0
  if u < 0.0 {
    return None
  }
  let alpha = @math.atan2(2.0, u + 4.0)
  let t = rs_wrap(rs_half_turn / 2.0 + theta + alpha)
  Some((t, u, rs_wrap(t - phi)))
}

///|
/// The formula of a family, in the frame it is given in.
fn rs_formula(
  family : Int32,
  x : Double,
  y : Double,
  phi : Double,
) -> (Double, Double, Double)? {
  let found = match family {
    0 => rs_csca(x, y, phi)
    1 => rs_cscb(x, y, phi)
    2 => rs_c_c_c(x, y, phi)
    3 => rs_c_cc(x, y, phi)
    4 => rs_cc_c(x, y, phi)
    5 => rs_ccu_cuc(x, y, phi)
    6 => rs_c_cucu_c(x, y, phi)
    7 => rs_c_c2sca(x, y, phi)
    8 => rs_c_c2scb(x, y, phi)
    9 => rs_csc2_ca(x, y, phi)
    10 => rs_csc2_cb(x, y, phi)
    _ => rs_c_c2sc2_c(x, y, phi)
  }
  match found {
    Some(params) => if rs_valid(params) { Some(params) } else { None }
    None => None
  }
}

///|
/// Parameters of a word in the frame its variant names.
fn rs_parameters(
  word : ReedsSheppWord,
  x : Double,
  y : Double,
  phi : Double,
) -> (Double, Double, Double)? {
  let code = word.code()
  let family = code / 4
  let variant = code % 4
  let reflected = variant % 2 == 1
  let reversed = variant >= 2
  let fx = if reversed { -x } else { x }
  let fy = if reflected { -y } else { y }
  let fphi = if reflected != reversed { -phi } else { phi }
  rs_formula(family, fx, fy, fphi)
}

///|
/// Order of parameters along the segments of a family (`3` is a half turn).
fn rs_layout(family : Int32) -> Array[Int32] {
  match family {
    5 | 6 => [0, 1, 1, 2]
    7 | 8 => [0, 3, 1, 2]
    9 | 10 => [0, 1, 3, 2]
    11 => [0, 3, 1, 3, 2]
    _ => [0, 1, 2]
  }
}

///|
/// Turn (`1` left, `-1` right, `0` straight) and travel direction (`1` / `-1`).
fn rs_shape(code : Int32) -> Array[(Double, Double)] {
  match code {
    0 => [(1.0, 1.0), (0.0, 1.0), (1.0, 1.0)]
    1 => [(-1.0, 1.0), (0.0, 1.0), (-1.0, 1.0)]
    2 => [(1.0, -1.0), (0.0, -1.0), (1.0, -1.0)]
    3 => [(-1.0, -1.0), (0.0, -1.0), (-1.0, -1.0)]
    4 => [(1.0, 1.0), (0.0, 1.0), (-1.0, 1.0)]
    5 => [(-1.0, 1.0), (0.0, 1.0), (1.0, 1.0)]
    6 => [(1.0, -1.0), (0.0, -1.0), (-1.0, -1.0)]
    7 => [(-1.0, -1.0), (0.0, -1.0), (1.0, -1.0)]
    8 => [(1.0, 1.0), (-1.0, -1.0), (1.0, 1.0)]
    9 => [(-1.0, 1.0), (1.0, -1.0), (-1.0, 1.0)]
    10 => [(1.0, -1.0), (-1.0, 1.0), (1.0, -1.0)]
    11 => [(-1.0, -1.0), (1.0, 1.0), (-1.0, -1.0)]
    12 => [(1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
    13 => [(-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)]
    14 => [(1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)]
    15 => [(-1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
    16 => [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0)]
    17 => [(-1.0, 1.0), (1.0, 1.0), (-1.0, -1.0)]
    18 => [(1.0, -1.0), (-1.0, -1.0), (1.0, 1.0)]
    19 => [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0)]
    20 => [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)]
    21 => [(-1.0, 1.0), (1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
    22 => [(1.0, -1.0), (-1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
    23 => [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)]
    24 => [(1.0, 1.0), (-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0)]
    25 => [(-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (1.0, 1.0)]
    26 => [(1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (-1.0, -1.0)]
    27 => [(-1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (1.0, -1.0)]
    28 => [(1.0, 1.0), (-1.0, -1.0), (0.0, -1.0), (1.0, -1.0)]
    29 => [(-1.0, 1.0), (1.0, -1.0), (0.0, -1.0), (-1.0, -1.0)]
    30 => [(1.0, -1.0), (-1.0, 1.0), (0.0, 1.0), (1.0, 1.0)]
    31 => [(-1.0, -1.0), (1.0, 1.0), (0.0, 1.0), (-1.0, 1.0)]
    32 => [(1.0, 1.0), (-1.0, -1.0), (0.0, -1.0), (-1.0, -1.0)]
    33 => [(-1.0, 1.0), (1.0, -1.0), (0.0, -1.0), (1.0, -1.0)]
    34 => [(1.0, -1.0), (-1.0, 1.0), (0.0, 1.0), (-1.0, 1.0)]
    35 => [(-1.0, -1.0), (1.0, 1.0), (0.0, 1.0), (1.0, 1.0)]
    36 => [(1.0, 1.0), (0.0, 1.0), (-1.0, 1.0), (1.0, -1.0)]
    37 => [(-1.0, 1.0), (0.0, 1.0), (1.0, 1.0), (-1.0, -1.0)]
    38 => [(1.0, -1.0), (0.0, -1.0), (-1.0, -1.0), (1.0, 1.0)]
    39 => [(-1.0, -1.0), (0.0, -1.0), (1.0, -1.0), (-1.0, 1.0)]
    40 => [(1.0, 1.0), (0.0, 1.0), (1.0, 1.0), (-1.0, -1.0)]
    41 => [(-1.0, 1.0), (0.0, 1.0), (-1.0, 1.0), (1.0, -1.0)]
    42 => [(1.0, -1.0), (0.0, -1.0), (1.0, -1.0), (-1.0, 1.0)]
    43 => [(-1.0, -1.0), (0.0, -1.0), (-1.0, -1.0), (1.0, 1.0)]
    44 => [(1.0, 1.0), (-1.0, -1.0), (0.0, -1.0), (1.0, -1.0), (-1.0, 1.0)]
    45 => [(-1.0, 1.0), (1.0, -1.0), (0.0, -1.0), (-1.0, -1.0), (1.0, 1.0)]
    46 => [(1.0, -1.0), (-1.0, 1.0), (0.0, 1.0), (1.0, 1.0), (-1.0, -1.0)]
    47 => [(-1.0, -1.0), (1.0, 1.0), (0.0, 1.0), (-1.0, 1.0), (1.0, -1.0)]
    _ => []
  }
}
