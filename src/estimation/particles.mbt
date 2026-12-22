///|
/// A particle filter over any plant that implements the model contract.
pub(all) struct ParticleFilter {
  model : &@spec.Model
  process : @vec.NDArray
  measurement : @vec.NDArray
  mut particles : Array[@vec.NDArray]
  mut weights : Array[Double]
  rng : &@rand_contract.Rng
}

///|
/// A particle filter with `samples` particles drawn around `state`.
pub fn ParticleFilter::new(
  model~ : &@spec.Model,
  process~ : @vec.NDArray,
  measurement~ : @vec.NDArray,
  state~ : @vec.NDArray,
  covariance~ : @vec.NDArray,
  rng~ : &@rand_contract.Rng,
  samples~ : Int32 = 1000,
) -> ParticleFilter raise @spec.Refused {
  let n = @spec.vlen(state)
  if samples < 2 {
    raise @spec.Refused::Range(got=samples.to_double(), low=2.0, high=1.0e9)
  }
  if @spec.mrows(covariance) != n || @spec.mcols(covariance) != n {
    raise @spec.Refused::Dimension(got=@spec.mrows(covariance), want=n)
  }
  let jitter = @spec.mscale(@spec.meye(n), 1.0e-12)
  let factor = @spec.mcholesky(@spec.madd(covariance, jitter))
  let particles = Array::makei(samples, fn(_) { @spec.vclone(state) })
  let weights = Array::make(samples, 1.0 / samples.to_double())
  for i in 0..<samples {
    let sample = @spec.vzeros(n)
    let noise = @spec.vzeros(n)
    for c in 0..<n {
      @spec.vset(noise, c, @rand.gauss(rng))
    }
    for r in 0..<n {
      let mut value = @spec.vget(state, r)
      for c in 0..<n {
        value = value + @spec.mget(factor, r, c) * @spec.vget(noise, c)
      }
      @spec.vset(sample, r, value)
    }
    particles[i] = sample
  }
  { model, process, measurement, particles, weights, rng, }
}

///|
/// The particles, for a caller that plots the cloud.
pub fn ParticleFilter::particles(self : ParticleFilter) -> Array[@vec.NDArray] {
  self.particles
}

///|
/// The weight of each particle.
pub fn ParticleFilter::weights(self : ParticleFilter) -> Array[Double] {
  self.weights
}

///|
pub impl @spec.Estimator for ParticleFilter with fn predict(self, u, dt) {
  let factor = matrix_sqrt(self.process)
  let n = @spec.mrows(factor)
  for i in 0..<self.particles.length() {
    let moved = self.model.step(self.particles[i], u, dt)
    for r in 0..<n {
      let mut noise = 0.0
      for c in 0..<n {
        noise = noise + @spec.mget(factor, r, c) * @rand.gauss(self.rng)
      }
      @spec.vset(moved, r, @spec.vget(moved, r) + noise)
    }
    self.particles[i] = moved
  }
}

///|
pub impl @spec.Estimator for ParticleFilter with fn correct(self, z) {
  let count = self.particles.length()
  let mut total = 0.0
  for i in 0..<count {
    let predicted = self.model.observe(self.particles[i])
    let innovation = @spec.vsub(z, predicted)
    let likelihood = gaussian_likelihood(self.measurement, innovation)
    let weight = self.weights[i] * likelihood
    self.weights[i] = weight
    total = total + weight
  }
  if total <= 0.0 || !total.is_finite() {
    for i in 0..<count {
      self.weights[i] = 1.0 / count.to_double()
    }
    return
  }
  for i in 0..<count {
    self.weights[i] = self.weights[i] / total
  }
  let mut squared = 0.0
  for i in 0..<count {
    squared = squared + self.weights[i] * self.weights[i]
  }
  let effective = 1.0 / squared
  if effective < count.to_double() / 2.0 {
    self.resample()
  }
}

///|
fn gaussian_likelihood(
  covariance : @vec.NDArray,
  innovation : @vec.NDArray,
) -> Double {
  let exponent = try {
    let solved = @spec.msolve_vec(covariance, innovation)
    -0.5 * @spec.vdot(innovation, solved)
  } catch {
    _ => -0.5 * @spec.vdot(innovation, innovation)
  }
  if exponent < -700.0 {
    0.0
  } else {
    @math.exp(exponent)
  }
}

///|
fn ParticleFilter::resample(self : ParticleFilter) -> Unit {
  let count = self.particles.length()
  let spacing = 1.0 / count.to_double()
  let first = @rand.random(self.rng) * spacing
  let resampled = Array::makei(count, fn(_) { @spec.vclone(self.particles[0]) })
  let mut cursor = 0
  let mut cumulative = self.weights[0]
  for i in 0..<count {
    let target = first + spacing * i.to_double()
    while target > cumulative && cursor < count - 1 {
      cursor = cursor + 1
      cumulative = cumulative + self.weights[cursor]
    }
    resampled[i] = @spec.vclone(self.particles[cursor])
  }
  for i in 0..<count {
    self.particles[i] = resampled[i]
    self.weights[i] = spacing
  }
}

///|
pub impl @spec.Estimator for ParticleFilter with fn state(self) {
  let mut mean = @spec.vzeros(@spec.vlen(self.particles[0]))
  for i in 0..<self.particles.length() {
    mean = @spec.vaxpy(mean, self.weights[i], self.particles[i])
  }
  mean
}

///|
pub impl @spec.Estimator for ParticleFilter with fn covariance(self) {
  let mean = self.state()
  let n = @spec.vlen(mean)
  let out = @spec.mzeros(n, n)
  for i in 0..<self.particles.length() {
    let deviation = @spec.vsub(self.particles[i], mean)
    for r in 0..<n {
      for c in 0..<n {
        @spec.madd_to(
          out,
          r,
          c,
          @spec.vget(deviation, r) * @spec.vget(deviation, c) * self.weights[i],
        )
      }
    }
  }
  out
}

///|
pub extend ParticleFilter with @spec.Estimator::{
  predict,
  correct,
  state,
  covariance,
}

///|
impl @debug.Debug for ParticleFilter with fn to_repr(self) {
  @debug.Repr::literal(
    "ParticleFilter(" + self.particles.length().to_string() + " particles)",
  )
}

///|
pub extend ParticleFilter with @debug.Debug::{to_repr}
