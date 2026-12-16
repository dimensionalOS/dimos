// Copyright 2026 Dimensional Inc.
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

//! A simulated lidar's sweep, as dimos.simulation.sensors.lidar.SimLidar casts one: its pattern's next points cast into a scene, thinned by grazing dropout and noised in range.

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rand_distr::StandardNormal;

use crate::pattern::Pattern;
use crate::scene::{Poses, Scene};
use crate::shapes::{self, Mat3, Vec3};

/// SimLidar's ReturnModel: range limits, range noise and grazing dropout.
pub struct Returns {
    pub blind_range: f64,
    pub max_range: f64,
    pub noise_floor_m: f64,
    pub noise_per_m: f64,
    pub incidence_exponent: f64,
    /// The chance of a return at each incidence (degrees), linear between them.
    pub incidence_deg: Vec<f64>,
    pub incidence_p_return: Vec<f64>,
}

/// The grazing incidence below which the noise stops growing, as SimLidar floors the cosine.
const MIN_COS_INCIDENCE: f64 = 0.05;

/// numpy's interp: linear between knots, the end values beyond them.
fn interp(x: f64, xs: &[f64], ys: &[f64]) -> f64 {
    let last = xs.len() - 1;
    if x <= xs[0] {
        return ys[0];
    }
    if x >= xs[last] {
        return ys[last];
    }
    let j = xs.partition_point(|&knot| knot <= x) - 1;
    if x == xs[j] {
        return ys[j];
    }
    let slope = (ys[j + 1] - ys[j]) / (xs[j + 1] - xs[j]);
    slope * (x - xs[j]) + ys[j]
}

pub struct Lidar {
    pub pattern: Pattern,
    pub returns: Returns,
    /// The global point index of the next point the pattern fires.
    pub next: u64,
    /// The lens's height above the sensor frame's origin, along its z.
    pub lens_height: f64,
    /// Dropout and range noise; seeded with SimLidar's seed, so a seed repeats its sweeps (numpy draws other numbers from the same seed).
    pub rng: StdRng,
}

impl Lidar {
    pub fn new(
        pattern: Pattern,
        returns: Returns,
        seed: u64,
        next: u64,
        lens_height: f64,
    ) -> Lidar {
        Lidar {
            pattern,
            returns,
            next,
            lens_height,
            rng: StdRng::seed_from_u64(seed),
        }
    }

    /// Every keep_every-th of the pattern's next n points cast from a sensor at `origin` rotated by `world_from_sensor`, as sensor-frame returns.
    pub fn sweep(
        &mut self,
        scene: &Scene,
        poses: &Poses,
        origin: Vec3,
        world_from_sensor: &Mat3,
        n: usize,
        keep_every: usize,
    ) -> Vec<[f32; 3]> {
        let skip =
            ((keep_every as u64 - self.next % keep_every as u64) % keep_every as u64) as usize;
        let directions: Vec<Vec3> = self
            .pattern
            .directions(self.next, n)
            .into_iter()
            .skip(skip)
            .step_by(keep_every)
            .collect();
        self.next += n as u64;
        let returns = &self.returns;
        let lens = [0.0, 0.0, self.lens_height];
        let from = shapes::to_world(world_from_sensor, lens);
        let lens_origin = [
            origin[0] + from[0],
            origin[1] + from[1],
            origin[2] + from[2],
        ];
        let world: Vec<Vec3> = directions
            .iter()
            .map(|d| shapes::to_world(world_from_sensor, *d))
            .collect();
        let hits = scene.cast(poses, lens_origin, &world, returns.max_range);
        // Drawn for every ray first, then the noise for those kept, in SimLidar's order.
        let mut kept = Vec::with_capacity(directions.len());
        for ((direction, world), (dist, normal)) in directions.iter().zip(&world).zip(hits) {
            let cos_incidence = shapes::dot(*world, normal).abs();
            let incidence = cos_incidence.clamp(0.0, 1.0).acos().to_degrees();
            let p_return = interp(
                incidence,
                &returns.incidence_deg,
                &returns.incidence_p_return,
            );
            let draw: f64 = self.rng.random();
            if dist > returns.blind_range && draw < p_return {
                kept.push((*direction, dist, cos_incidence));
            }
        }
        kept.into_iter()
            .map(|(direction, dist, cos_incidence)| {
                let sigma = returns.noise_floor_m.hypot(returns.noise_per_m * dist)
                    / cos_incidence
                        .max(MIN_COS_INCIDENCE)
                        .powf(returns.incidence_exponent);
                let noise: f64 = self.rng.sample(StandardNormal);
                let range = dist + noise * sigma;
                [0, 1, 2].map(|i| (direction[i] * range + lens[i]) as f32)
            })
            .collect()
    }
}
