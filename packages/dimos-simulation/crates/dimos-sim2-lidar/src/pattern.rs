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

//! Scan patterns ported from dimos.sim2.sensors.lidar.config.UniformScan and dimos.sim2.sensors.lidar.airy.AiryScan / dimos.simulation.sensors.airy.pattern.

const NS_PER_SECOND: i64 = 1_000_000_000;

/// A ray's unit sensor-axis direction, its firing offset (ns) within the sweep, and its laser channel.
pub struct Rays {
    pub directions: Vec<[f64; 3]>,
    pub offsets_ns: Vec<i64>,
    pub lines: Vec<u8>,
}

pub trait ScanPattern {
    fn rays(&self, start_ns: i64, duration_ns: i64) -> Rays;
}

/// A plain test pattern: rays evenly round a turn, cycling through a few elevations.
pub struct UniformScan {
    pub rays_per_scan: usize,
    pub elevations: Vec<f64>,
}

impl Default for UniformScan {
    fn default() -> Self {
        UniformScan {
            rays_per_scan: 720,
            elevations: vec![-0.65, -0.3, 0.0, 0.15],
        }
    }
}

impl ScanPattern for UniformScan {
    fn rays(&self, _start_ns: i64, duration_ns: i64) -> Rays {
        let n = self.rays_per_scan;
        let mut directions = Vec::with_capacity(n);
        let mut offsets_ns = Vec::with_capacity(n);
        let mut lines = Vec::with_capacity(n);
        for i in 0..n {
            let az = -std::f64::consts::PI + 2.0 * std::f64::consts::PI * (i as f64) / n as f64;
            let el = self.elevations[i % self.elevations.len()];
            directions.push([el.cos() * az.cos(), el.cos() * az.sin(), el.sin()]);
            offsets_ns.push((i as i64) * duration_ns / n as i64);
            lines.push((i % self.elevations.len()) as u8);
        }
        Rays {
            directions,
            offsets_ns,
            lines,
        }
    }
}

// dimos.simulation.sensors.airy.pattern's beam table, two M20 Airy units.
const BEAMS: usize = 96;
const AZIMUTH_STEPS: i64 = 900;
const FRAME_RATE: f64 = 10.0;
#[rustfmt::skip]
const ELEVATION_DEG: [f64; BEAMS] = [
    -0.11, 0.83, 1.82, 2.72, 3.795, 4.795, 5.76, 6.6, 7.68, 8.64, 9.57, 10.455,
    11.465, 12.39, 13.345, 14.21, 15.225, 16.155, 17.08, 18.005, 18.99, 19.9, 20.825, 21.735,
    22.675, 23.6, 24.53, 25.34, 26.365, 27.28, 28.195, 29.065, 30.05, 30.945, 31.85, 32.755,
    33.7, 34.6, 35.505, 36.385, 37.36, 38.245, 39.16, 40.045, 41.035, 41.88, 42.8, 43.705,
    44.61, 45.5, 46.4, 47.29, 48.285, 49.135, 50.05, 50.96, 51.98, 52.785, 53.685, 54.6,
    55.615, 56.455, 57.39, 58.285, 59.3, 60.13, 61.045, 61.965, 63.045, 63.81, 64.735, 65.65,
    66.615, 67.48, 68.415, 69.345, 70.375, 71.22, 72.15, 73.135, 74.225, 75.025, 75.96, 76.91,
    78.005, 78.83, 79.765, 80.74, 81.775, 82.65, 83.59, 84.6, 85.725, 86.525, 87.57, 88.475,
];
#[rustfmt::skip]
const AZIMUTH_OFFSET_DEG: [f64; BEAMS] = [
    -1.63, -1.67, -1.69, -1.72, -1.74, -1.77, -1.79, -1.82, -1.84, -1.87, -1.89, -1.91,
    1.3, 1.3, 1.31, 1.32, 1.33, 1.34, 1.34, 1.36, 1.37, 1.38, 1.39, 1.41,
    -1.81, -1.83, -1.86, -1.87, -1.9, -1.92, -1.94, -1.96, -1.99, -2.01, -2.03, -2.05,
    1.59, 1.6, 1.62, 1.63, 1.64, 1.66, 1.68, 1.7, 1.72, 1.74, 1.77, 1.8,
    -2.47, -2.49, -2.52, -2.55, -2.57, -2.6, -2.63, -2.65, -2.68, -2.81, -2.93, -2.97,
    2.14, 2.17, 2.22, 2.26, 2.3, 2.34, 2.39, 2.45, 2.51, 2.58, 2.64, 2.72,
    -5.05, -5.61, -5.79, -5.99, -6.2, -6.45, -6.71, -7.01, -7.35, -7.75, -8.19, -8.7,
    4.73, 5.09, 5.52, 6.05, 6.71, 7.58, 8.71, 10.38, 12.93, 15.49, 23.52, 35.04,
];

fn floor_div(a: i128, b: i128) -> i128 {
    a.div_euclid(b)
}

fn ceil_div(a: i128, b: i128) -> i128 {
    let q = floor_div(a, b);
    if a.rem_euclid(b) > 0 {
        q + 1
    } else {
        q
    }
}

fn airy_direction(global_index: i64) -> [f64; 3] {
    let beam = global_index.rem_euclid(BEAMS as i64) as usize;
    let step = global_index.div_euclid(BEAMS as i64);
    let azimuth = 2.0 * std::f64::consts::PI * (step as f64) / AZIMUTH_STEPS as f64
        + AZIMUTH_OFFSET_DEG[beam].to_radians();
    let elevation = ELEVATION_DEG[beam].to_radians();
    [
        elevation.cos() * azimuth.cos(),
        -elevation.cos() * azimuth.sin(),
        elevation.sin(),
    ]
}

/// The Airy's beams over a span of a sweep: every beam at every keep_every-th azimuth step, the kept steps shifted by one each sweep.
pub struct AiryScan {
    pub keep_every: i64,
}

impl AiryScan {
    /// The kept azimuth steps (global indices) over a span, and each one's offset from its start (ns).
    fn steps(&self, start_ns: i64, duration_ns: i64) -> (Vec<i64>, Vec<i64>) {
        let rate = (AZIMUTH_STEPS as f64 * FRAME_RATE).round() as i64;
        let first = ceil_div(start_ns as i128 * rate as i128, NS_PER_SECOND as i128) as i64;
        let stop = ceil_div(
            (start_ns + duration_ns) as i128 * rate as i128,
            NS_PER_SECOND as i128,
        ) as i64;
        let phase = first as i128 * NS_PER_SECOND as i128 - start_ns as i128 * rate as i128;
        let mut steps = Vec::new();
        let mut offsets = Vec::new();
        for step in first..stop {
            let sweep = step.div_euclid(AZIMUTH_STEPS);
            let local = step.rem_euclid(AZIMUTH_STEPS);
            if (local + sweep).rem_euclid(self.keep_every) != 0 {
                continue;
            }
            steps.push(step);
            let numerator = (step - first) as i128 * NS_PER_SECOND as i128 + phase;
            offsets.push(floor_div(numerator, rate as i128) as i64);
        }
        (steps, offsets)
    }
}

impl ScanPattern for AiryScan {
    fn rays(&self, start_ns: i64, duration_ns: i64) -> Rays {
        let (steps, step_offsets) = self.steps(start_ns, duration_ns);
        let mut directions = Vec::with_capacity(steps.len() * BEAMS);
        let mut offsets_ns = Vec::with_capacity(steps.len() * BEAMS);
        let mut lines = Vec::with_capacity(steps.len() * BEAMS);
        for (step, &offset) in steps.iter().zip(&step_offsets) {
            for beam in 0..BEAMS {
                directions.push(airy_direction(step * BEAMS as i64 + beam as i64));
                offsets_ns.push(offset);
                lines.push(beam as u8);
            }
        }
        Rays {
            directions,
            offsets_ns,
            lines,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uniform_scan_fills_a_whole_turn_with_unit_directions() {
        let pattern = UniformScan::default();
        let rays = pattern.rays(0, 100_000_000);
        assert_eq!(rays.directions.len(), 720);
        for d in &rays.directions {
            let norm = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            assert!((norm - 1.0).abs() < 1e-9);
        }
        assert_eq!(*rays.offsets_ns.last().unwrap(), 719 * 100_000_000 / 720);
    }

    #[test]
    fn airy_scan_keeps_every_nth_step_and_fires_all_beams() {
        let pattern = AiryScan { keep_every: 1 };
        let rays = pattern.rays(0, 100_000_000); // one whole sweep at 10 Hz
        assert_eq!(rays.directions.len(), 900 * BEAMS);
        for d in &rays.directions {
            let norm = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            assert!((norm - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn keep_every_thins_the_steps_but_still_covers_every_azimuth_eventually() {
        let pattern = AiryScan { keep_every: 2 };
        let (first_steps, _) = pattern.steps(0, 100_000_000);
        let (second_steps, _) = pattern.steps(100_000_000, 100_000_000);
        assert_eq!(first_steps.len(), 450);
        assert_eq!(second_steps.len(), 450);
        // Between the two sweeps every azimuth step within a turn is cast once.
        let mut seen: Vec<i64> = first_steps
            .iter()
            .chain(&second_steps)
            .map(|s| s.rem_euclid(AZIMUTH_STEPS))
            .collect();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), AZIMUTH_STEPS as usize);
    }
}
