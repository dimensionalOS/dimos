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

//! Scan patterns ported from dimos.sim2.sensors.lidar.config.UniformScan, dimos.sim2.sensors.lidar.airy.AiryScan / dimos.simulation.sensors.airy.pattern and dimos.sim2.sensors.lidar.mid360.Mid360Scan / dimos.simulation.sensors.mid360.pattern.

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

/// The Livox Mid-360's non-repeating sweep: each channel's direction is a 2D Fourier series in its fast (azimuth) and slow (elevation) rotor phases, every keep_every-th group of four firings kept.
pub struct Mid360Scan {
    /// Firings a second, the channels fired round-robin at that rate.
    pub point_rate: f64,
    pub channels: i64,
    pub freq_fast: f64,
    pub freq_slow: f64,
    /// Each harmonic's (fast order, slow order): its phase is 2 pi (freq_fast * fast + freq_slow * slow) t.
    pub harmonics: Vec<(i64, i64)>,
    /// Each harmonic's complex coefficient for the four channels' x, y, z (12 a harmonic), real and imaginary parts.
    pub coefs_re: Vec<f64>,
    pub coefs_im: Vec<f64>,
    pub keep_every: i64,
}

impl Mid360Scan {
    pub fn new(
        point_rate: f64,
        channels: i64,
        freq_fast: f64,
        freq_slow: f64,
        harmonics: Vec<(i64, i64)>,
        coefs_re: Vec<f64>,
        coefs_im: Vec<f64>,
        keep_every: i64,
    ) -> Result<Mid360Scan, String> {
        if point_rate <= 0.0 || channels < 1 {
            return Err("a Mid-360 pattern needs a positive point rate and channel count".into());
        }
        let width = (channels * 3) as usize;
        if harmonics.is_empty()
            || coefs_re.len() != harmonics.len() * width
            || coefs_im.len() != coefs_re.len()
        {
            return Err(format!(
                "a Mid-360 pattern needs {width} real and imaginary coefficients per harmonic"
            ));
        }
        if keep_every < 1 {
            return Err("a Mid-360 pattern keeps a positive every-nth group".into());
        }
        Ok(Mid360Scan {
            point_rate,
            channels,
            freq_fast,
            freq_slow,
            harmonics,
            coefs_re,
            coefs_im,
            keep_every,
        })
    }

    /// The unit sensor-frame direction of global firing index `firing`.
    pub fn direction(&self, firing: i64) -> [f64; 3] {
        let group = firing.div_euclid(self.channels);
        let channel = firing.rem_euclid(self.channels) as usize;
        let t = group as f64 / (self.point_rate / self.channels as f64);
        let width = (self.channels * 3) as usize;
        let mut point = [0.0; 3];
        for (h, &(fast, slow)) in self.harmonics.iter().enumerate() {
            let hz = self.freq_fast * fast as f64 + self.freq_slow * slow as f64;
            let (sin, cos) = (std::f64::consts::TAU * hz * t).sin_cos();
            for (axis, value) in point.iter_mut().enumerate() {
                let at = h * width + 3 * channel + axis;
                // The real part of the harmonic's phasor times its complex coefficient.
                let real = cos * self.coefs_re[at] - sin * self.coefs_im[at];
                *value += real;
            }
        }
        let norm = (point[0] * point[0] + point[1] * point[1] + point[2] * point[2]).sqrt();
        [point[0] / norm, point[1] / norm, point[2] / norm]
    }
}

impl ScanPattern for Mid360Scan {
    fn rays(&self, start_ns: i64, duration_ns: i64) -> Rays {
        let period_ns = (NS_PER_SECOND as f64 / self.point_rate).round() as i64;
        // Both ends of the half-open span take the first firing at or after them, so consecutive sweeps tile every firing once.
        let first = ceil_div(start_ns as i128, period_ns as i128) as i64;
        let stop = ceil_div((start_ns + duration_ns) as i128, period_ns as i128) as i64;
        let mut directions = Vec::new();
        let mut offsets_ns = Vec::new();
        let mut lines = Vec::new();
        for firing in first..stop {
            if firing.div_euclid(self.channels).rem_euclid(self.keep_every) != 0 {
                continue;
            }
            directions.push(self.direction(firing));
            offsets_ns.push(firing * period_ns - start_ns);
            lines.push(firing.rem_euclid(self.channels) as u8);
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
    fn decimated_sweeps_rotate_until_every_azimuth_is_cast() {
        // Every 20th of 900 steps once cast the same rays each sweep; the kept steps now move each sweep, whatever divides 900.
        for keep_every in [2, 4, 5, 19, 20, 30] {
            let pattern = AiryScan { keep_every };
            let sweeps: Vec<Vec<i64>> = (0..keep_every)
                .map(|sweep| {
                    let (steps, _) = pattern.steps(sweep * 100_000_000, 100_000_000);
                    steps.iter().map(|s| s.rem_euclid(AZIMUTH_STEPS)).collect()
                })
                .collect();
            assert_ne!(sweeps[0], sweeps[1]);
            let most = (AZIMUTH_STEPS + keep_every - 1) / keep_every;
            assert!(sweeps.iter().all(|s| s.len() as i64 <= most));
            let mut seen: Vec<i64> = sweeps.concat();
            seen.sort_unstable();
            seen.dedup();
            assert_eq!(seen.len(), AZIMUTH_STEPS as usize);
        }
    }
}
