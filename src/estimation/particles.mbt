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

///|
/// Computes the KLD-sampling target particle count (Fox 2003) from the number
/// of occupied spatial bins `k`, clamped to `[min_samples, max_samples]`.
pub fn kld_sample_count(
  bins~ : Int32,
  min_samples~ : Int32 = 50,
  max_samples~ : Int32 = 2000,
  epsilon~ : Double = 0.05,
  z_quantile~ : Double = 2.3263,
) -> Int32 {
  if bins <= 1 {
    return min_samples
  }
  let km1 = (bins - 1).to_double()
  let inner = 1.0 - 2.0 / (9.0 * km1) + (2.0 / (9.0 * km1)).sqrt() * z_quantile
  let n = km1 / (2.0 * epsilon) * inner * inner * inner
  let count = n.to_int() + 1
  if count < min_samples {
    min_samples
  } else if count > max_samples {
    max_samples
  } else {
    count
  }
}

///|
/// KLD-adaptive Monte Carlo Localization (`Amcl`) wrapper around
/// `ParticleFilter` that expands or contracts the active particle count based
/// on occupied spatial bins.
pub struct Amcl {
  filter : ParticleFilter
  min_samples : Int32
  max_samples : Int32
  bin_size : Double
  epsilon : Double
  z_quantile : Double
}

///|
/// Creates a KLD-adaptive `Amcl` estimator with dynamic sample bounds
/// `[min_samples, max_samples]` and bin edge length `bin_size`.
pub fn Amcl::new(
  model~ : &@spec.Model,
  process~ : @vec.NDArray,
  measurement~ : @vec.NDArray,
  state~ : @vec.NDArray,
  covariance~ : @vec.NDArray,
  rng~ : &@rand_contract.Rng,
  min_samples~ : Int32 = 50,
  max_samples~ : Int32 = 1000,
  bin_size~ : Double = 0.25,
  epsilon~ : Double = 0.05,
  z_quantile~ : Double = 2.3263,
) -> Amcl raise @spec.Refused {
  let lo = if min_samples < 2 { 2 } else { min_samples }
  let hi = if max_samples < lo { lo } else { max_samples }
  let filter = ParticleFilter::new(
    model~,
    process~,
    measurement~,
    state~,
    covariance~,
    rng~,
    samples=hi,
  )
  {
    filter,
    min_samples: lo,
    max_samples: hi,
    bin_size: if bin_size > 1.0e-6 {
      bin_size
    } else {
      0.25
    },
    epsilon,
    z_quantile,
  }
}

///|
/// Current active particle count.
pub fn Amcl::particle_count(self : Amcl) -> Int32 {
  self.filter.particles.length()
}

///|
/// Propagates particles forward by `dt`.
pub fn Amcl::predict(self : Amcl, u : @vec.NDArray, dt : Double) -> Unit {
  self.filter.predict(u, dt)
}

///|
/// Updates particle weights from observation `z` and performs KLD-adaptive
/// resampling to shrink/expand the cloud based on occupied spatial bins.
pub fn Amcl::correct(self : Amcl, z : @vec.NDArray) -> Unit raise @spec.Refused {
  self.filter.correct(z)
  let bins : Map[(Int32, Int32), Bool] = Map([])
  let count = self.filter.particles.length()
  let mut w_sum = 0.0
  for i in 0..<count {
    let p = self.filter.particles[i]
    let bx = (@spec.vget(p, 0) / self.bin_size).floor().to_int()
    let by = if @spec.vlen(p) > 1 {
      (@spec.vget(p, 1) / self.bin_size).floor().to_int()
    } else {
      0
    }
    bins.set((bx, by), true)
    w_sum = w_sum + self.filter.weights[i]
  }
  let target = kld_sample_count(
    bins=bins.length(),
    min_samples=self.min_samples,
    max_samples=self.max_samples,
    epsilon=self.epsilon,
    z_quantile=self.z_quantile,
  )
  if target != count && w_sum > 0.0 {
    let spacing = 1.0 / target.to_double()
    let first = @rand.random(self.filter.rng) * spacing
    let next_p = Array::makei(target, fn(_) {
      @spec.vclone(self.filter.particles[0])
    })
    let mut cursor = 0
    let mut cum = self.filter.weights[0] / w_sum
    for i in 0..<target {
      let needle = first + spacing * i.to_double()
      while needle > cum && cursor < count - 1 {
        cursor = cursor + 1
        cum = cum + self.filter.weights[cursor] / w_sum
      }
      next_p[i] = @spec.vclone(self.filter.particles[cursor])
    }
    self.filter.particles = next_p
    self.filter.weights = Array::make(target, spacing)
  }
}

///|
/// Weighted mean state estimate.
pub fn Amcl::state(self : Amcl) -> @vec.NDArray {
  self.filter.state()
}

///|
/// Weighted state covariance estimate.
pub fn Amcl::covariance(self : Amcl) -> @vec.NDArray {
  self.filter.covariance()
}
