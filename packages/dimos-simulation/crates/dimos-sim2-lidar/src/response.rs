// Copyright 2026-2027 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! A port of dimos.sim2.sensors.lidar.returns.LidarReturns.measure: detection range by reflectivity, grazing dropout, incidence-scaled range noise; "no falloff" is just its inert parameterization below, never a separate Option (native_config bans those).

use rand::Rng;

/// A lidar's falloff and noise model, a flat port of ReturnModel (its blind_range/max_range are the sweep's own min_range/max_range).
#[derive(Debug, Clone)]
pub struct ResponseModel {
    pub noise_floor_m: f64,
    pub noise_per_m: f64,
    pub incidence_exponent: f64,
    pub min_cos_incidence: f64,
    pub incidence_deg: Vec<f64>,
    pub incidence_p_return: Vec<f64>,
    pub reference_range_m: f64,
    pub reference_reflectivity: f64,
    pub default_reflectivity: f64,
}

/// Linear interpolation, clamped at the ends (a port of numpy.interp for sorted float knots).
fn interp_f64(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    if x <= xp[0] {
        return fp[0];
    }
    let last = xp.len() - 1;
    if x >= xp[last] {
        return fp[last];
    }
    let mut i = 0;
    while xp[i + 1] < x {
        i += 1;
    }
    let t = (x - xp[i]) / (xp[i + 1] - xp[i]);
    fp[i] + t * (fp[i + 1] - fp[i])
}

/// One standard-normal draw (Box-Muller) from a uniform RNG, to match the Gaussian range noise `measure()` adds.
fn standard_normal(rng: &mut impl Rng) -> f64 {
    let u1: f64 = rng.gen_range(f64::EPSILON..1.0);
    let u2: f64 = rng.gen_range(0.0..1.0);
    (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
}

impl ResponseModel {
    /// No falloff: every hit within [min_range, max_range] is kept unchanged, as a sensor with no reflectivity model behaves.
    pub fn inert(max_range: f64) -> ResponseModel {
        ResponseModel {
            noise_floor_m: 0.0,
            noise_per_m: 0.0,
            incidence_exponent: 1.0,
            min_cos_incidence: 1.0,
            incidence_deg: vec![0.0],
            incidence_p_return: vec![1.0],
            reference_range_m: max_range,
            reference_reflectivity: 1.0,
            default_reflectivity: 1.0,
        }
    }

    /// How far a target of `default_reflectivity` returns: received power goes as reflectivity / range^2, so range as sqrt(reflectivity), up to `max_range`.
    pub fn detection_range(&self, max_range: f64) -> f64 {
        let scaled = self.reference_range_m
            * (self.default_reflectivity / self.reference_reflectivity).sqrt();
        scaled.min(max_range)
    }

    /// The measured range of one hit (negative: no return), from its raw distance and the ray/normal incidence.
    pub fn measure(
        &self,
        distance: f64,
        cos_incidence: f64,
        max_range: f64,
        rng: &mut impl Rng,
    ) -> f64 {
        let cosine = cos_incidence.abs().min(1.0);
        if distance > self.detection_range(max_range) {
            return -1.0;
        }
        let incidence_deg = cosine.acos().to_degrees();
        let p_return = interp_f64(incidence_deg, &self.incidence_deg, &self.incidence_p_return);
        if rng.gen::<f64>() >= p_return {
            return -1.0;
        }
        let sigma = self.noise_floor_m.hypot(self.noise_per_m * distance)
            / cosine
                .max(self.min_cos_incidence)
                .powf(self.incidence_exponent);
        distance + standard_normal(rng) * sigma
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;
    use rand_chacha::ChaCha8Rng;

    #[test]
    fn inert_model_keeps_every_hit_within_max_range_unchanged() {
        let model = ResponseModel::inert(40.0);
        let mut rng = ChaCha8Rng::seed_from_u64(0);
        assert_eq!(model.measure(12.3, 0.9, 40.0, &mut rng), 12.3);
        assert_eq!(model.detection_range(40.0), 40.0);
    }

    #[test]
    fn reflectivity_below_reference_shrinks_the_detection_range() {
        // Airy production numbers: reference 30 m at 10% reflectivity, 20% default surfaces.
        let model = ResponseModel {
            reference_range_m: 30.0,
            reference_reflectivity: 0.1,
            default_reflectivity: 0.2,
            ..ResponseModel::inert(60.0)
        };
        let reach = model.detection_range(60.0);
        assert!((reach - 30.0 * 2.0_f64.sqrt()).abs() < 1e-9);
        let mut rng = ChaCha8Rng::seed_from_u64(0);
        assert_eq!(model.measure(reach + 0.01, 1.0, 60.0, &mut rng), -1.0);
    }

    #[test]
    fn grazing_incidence_drops_returns_by_the_table() {
        let model = ResponseModel {
            incidence_deg: vec![0.0, 80.0],
            incidence_p_return: vec![1.0, 0.0],
            ..ResponseModel::inert(60.0)
        };
        let mut rng = ChaCha8Rng::seed_from_u64(0);
        // cos(incidence) near 0 means a near-90-degree ray: always dropped by the table above.
        assert_eq!(model.measure(10.0, 0.001, 60.0, &mut rng), -1.0);
    }
}
