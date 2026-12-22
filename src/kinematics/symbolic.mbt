///|
/// Builds exact rationalized symbolic forward kinematics for a planar 2-link
/// manipulator `(x, y) = (l1 cos(q1) + l2 cos(q1 + q2), l1 sin(q1) + l2 sin(q1 + q2))`
/// in `moonsym/expr::SymArena` and runs `moonsym/codegen::cse`.
pub fn planar_2link_symbolic(
  l1 : Double,
  l2 : Double,
) -> (@symexpr.SymArena, Array[@symexpr.ExprId], @symcode.CseProgram) {
  let arena = @symexpr.SymArena::new()
  let scale = 10000L
  let l1_id = arena.rat((l1 * scale.to_double()).round().to_int64(), scale)
  let l2_id = arena.rat((l2 * scale.to_double()).round().to_int64(), scale)
  let q1 = arena.sym("q1")
  let q2 = arena.sym("q2")
  let q12 = arena.add(q1, q2)
  let x = arena.add(
    arena.mul(l1_id, arena.cos(q1)),
    arena.mul(l2_id, arena.cos(q12)),
  )
  let y = arena.add(
    arena.mul(l1_id, arena.sin(q1)),
    arena.mul(l2_id, arena.sin(q12)),
  )
  let outputs = [x, y]
  let cse = @symcode.cse(arena, outputs)
  (arena, outputs, cse)
}

///|
/// Computes the symbolic sparse Jacobian via `moonsym/codegen::sparse_jacobian`
/// and evaluates it numerically at `vars -> q` into a dense `@vec.NDArray`.
pub fn symbolic_jacobian_eval(
  arena : @symexpr.SymArena,
  outputs : Array[@symexpr.ExprId],
  vars : Array[String],
  q : Array[Double],
) -> (@vec.NDArray, Array[@symcode.SparseEntry]) raise @spec.Refused {
  if vars.length() == 0 || outputs.length() == 0 {
    raise @spec.Refused::Empty
  }
  if q.length() != vars.length() {
    raise @spec.Refused::Dimension(got=q.length(), want=vars.length())
  }
  let env : Map[String, Double] = Map([])
  for i = 0; i < vars.length(); i = i + 1 {
    env[vars[i]] = q[i]
  }
  let sparse = @symcode.sparse_jacobian(arena, outputs, vars)
  let j_mat = @spec.mzeros(outputs.length(), vars.length())
  for entry in sparse {
    let val = arena.eval(entry.expr, env)
    @spec.mset(j_mat, entry.row, entry.col, val)
  }
  (j_mat, sparse)
}
