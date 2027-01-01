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

//! Scan patterns ported from dimos.sim2.sensors.lidar.config.UniformScan, dimos.sim2.sensors.lidar.airy.AiryScan / dimos.simulation.sensors.airy.pattern and dimos.sim2.sensors.lidar.mid360.Mid360Scan / dimos.simulation.sensors.mid360.pattern.

use crate::constants::{AXES, NS_PER_SECOND};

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

impl ScanPattern for UniformScan {
    fn rays(&self, _start_ns: i64, duration_ns: i64) -> Rays {
        let n = self.rays_per_scan;
        let mut directions = Vec::with_capacity(n);
        let mut offsets_ns = Vec::with_capacity(n);
        let mut lines = Vec::with_capacity(n);
        for i in 0..n {
            let az = -std::f64::consts::PI + std::f64::consts::TAU * (i as f64) / n as f64;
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

/// The Airy's beams over a span of a sweep: every beam at every keep_every-th azimuth step, the kept steps shifted by one each sweep.
pub struct AiryScan {
    pub keep_every: i64,
    /// Each beam's elevation and azimuth offset (radians): the beam table dimos.simulation.sensors.airy.pattern holds, sent by the Python module.
    pub elevation: Vec<f64>,
    pub azimuth_offset: Vec<f64>,
    /// Azimuth steps a turn, and turns a second.
    pub azimuth_steps: i64,
    pub frame_rate: f64,
}

impl AiryScan {
    /// This scan, or why its beam table cannot fire.
    pub fn validated(self) -> Result<AiryScan, String> {
        if self.elevation.is_empty() || self.elevation.len() != self.azimuth_offset.len() {
            return Err("the Airy needs one elevation and one azimuth offset per beam".into());
        }
        if self.elevation.len() > usize::from(u8::MAX) + 1 {
            return Err("the Airy's beams are numbered by a u8 line".into());
        }
        if self.azimuth_steps <= 0 || !(self.frame_rate.is_finite() && self.frame_rate > 0.0) {
            return Err("the Airy needs positive azimuth steps and frame rate".into());
        }
        if self.keep_every <= 0 {
            return Err("keep_every must be positive".into());
        }
        Ok(self)
    }

    fn direction(&self, global_index: i64) -> [f64; 3] {
        let beams = self.elevation.len() as i64;
        let beam = global_index.rem_euclid(beams) as usize;
        let step = global_index.div_euclid(beams);
        let azimuth = std::f64::consts::TAU * (step as f64) / self.azimuth_steps as f64
            + self.azimuth_offset[beam];
        let elevation = self.elevation[beam];
        [
            elevation.cos() * azimuth.cos(),
            -elevation.cos() * azimuth.sin(),
            elevation.sin(),
        ]
    }

    /// The kept azimuth steps (global indices) over a span, and each one's offset from its start (ns).
    fn steps(&self, start_ns: i64, duration_ns: i64) -> (Vec<i64>, Vec<i64>) {
        let rate = (self.azimuth_steps as f64 * self.frame_rate).round() as i64;
        let first = ceil_div(start_ns as i128 * rate as i128, NS_PER_SECOND as i128) as i64;
        let stop = ceil_div(
            (start_ns + duration_ns) as i128 * rate as i128,
            NS_PER_SECOND as i128,
        ) as i64;
        let phase = first as i128 * NS_PER_SECOND as i128 - start_ns as i128 * rate as i128;
        let mut steps = Vec::new();
        let mut offsets = Vec::new();
        for step in first..stop {
            let sweep = step.div_euclid(self.azimuth_steps);
            let local = step.rem_euclid(self.azimuth_steps);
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
        let beams = self.elevation.len();
        let mut directions = Vec::with_capacity(steps.len() * beams);
        let mut offsets_ns = Vec::with_capacity(steps.len() * beams);
        let mut lines = Vec::with_capacity(steps.len() * beams);
        for (step, &offset) in steps.iter().zip(&step_offsets) {
            for beam in 0..beams {
                directions.push(self.direction(step * beams as i64 + beam as i64));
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
    /// The scan itself when its fields describe a pattern that can fire.
    pub fn validated(self) -> Result<Mid360Scan, String> {
        if self.point_rate <= 0.0 || self.channels < 1 {
            return Err("a Mid-360 pattern needs a positive point rate and channel count".into());
        }
        let width = self.channels as usize * AXES;
        if self.harmonics.is_empty()
            || self.coefs_re.len() != self.harmonics.len() * width
            || self.coefs_im.len() != self.coefs_re.len()
        {
            return Err(format!(
                "a Mid-360 pattern needs {width} real and imaginary coefficients per harmonic"
            ));
        }
        if self.keep_every < 1 {
            return Err("a Mid-360 pattern keeps a positive every-nth group".into());
        }
        Ok(self)
    }

    /// The unit sensor-frame direction of global firing index `firing`.
    pub fn direction(&self, firing: i64) -> [f64; 3] {
        let group = firing.div_euclid(self.channels);
        let channel = firing.rem_euclid(self.channels) as usize;
        let t = group as f64 / (self.point_rate / self.channels as f64);
        let width = self.channels as usize * AXES;
        let mut point = [0.0; 3];
        for (h, &(fast, slow)) in self.harmonics.iter().enumerate() {
            let hz = self.freq_fast * fast as f64 + self.freq_slow * slow as f64;
            let (sin, cos) = (std::f64::consts::TAU * hz * t).sin_cos();
            for (axis, value) in point.iter_mut().enumerate() {
                let at = h * width + AXES * channel + axis;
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

    // Half-degree rays, the Python UniformScan's default.
    const UNIFORM_RAYS_PER_SCAN: usize = 720;

    /// The Airy's beam table as sim2's lidar module sends it (tests/fixtures/airy_beams.json, from airy_pattern_fields()).
    fn airy(keep_every: i64) -> AiryScan {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/fixtures/airy_beams.json"
        );
        let beams: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        let angles = |key: &str| -> Vec<f64> {
            beams[key]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap())
                .collect()
        };
        AiryScan {
            keep_every,
            elevation: angles("airy_elevation"),
            azimuth_offset: angles("airy_azimuth_offset"),
            azimuth_steps: beams["airy_azimuth_steps"].as_i64().unwrap(),
            frame_rate: beams["airy_frame_rate"].as_f64().unwrap(),
        }
        .validated()
        .unwrap()
    }

    #[test]
    fn uniform_scan_fills_a_whole_turn_with_unit_directions() {
        let pattern = UniformScan {
            rays_per_scan: UNIFORM_RAYS_PER_SCAN,
            elevations: vec![-0.65, -0.3, 0.0, 0.15],
        };
        let rays = pattern.rays(0, 100_000_000);
        assert_eq!(rays.directions.len(), UNIFORM_RAYS_PER_SCAN);
        for d in &rays.directions {
            let norm = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            assert!((norm - 1.0).abs() < 1e-9);
        }
        assert_eq!(
            *rays.offsets_ns.last().unwrap(),
            (UNIFORM_RAYS_PER_SCAN as i64 - 1) * 100_000_000 / UNIFORM_RAYS_PER_SCAN as i64
        );
    }

    #[test]
    fn airy_scan_keeps_every_nth_step_and_fires_all_beams() {
        let pattern = airy(1);
        let sweep_ns = (NS_PER_SECOND as f64 / pattern.frame_rate).round() as i64;
        let rays = pattern.rays(0, sweep_ns);
        assert_eq!(
            rays.directions.len(),
            pattern.azimuth_steps as usize * pattern.elevation.len()
        );
        for d in &rays.directions {
            let norm = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            assert!((norm - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn decimated_sweeps_rotate_until_every_azimuth_is_cast() {
        // Every 20th of 900 steps once cast the same rays each sweep; the kept steps now move each sweep, whatever divides 900.
        for keep_every in [2, 4, 5, 19, 20, 30] {
            let pattern = airy(keep_every);
            let azimuth_steps = pattern.azimuth_steps;
            let sweeps: Vec<Vec<i64>> = (0..keep_every)
                .map(|sweep| {
                    let (steps, _) = pattern.steps(sweep * 100_000_000, 100_000_000);
                    steps.iter().map(|s| s.rem_euclid(azimuth_steps)).collect()
                })
                .collect();
            assert_ne!(sweeps[0], sweeps[1]);
            let most = (azimuth_steps + keep_every - 1) / keep_every;
            assert!(sweeps.iter().all(|s| s.len() as i64 <= most));
            let mut seen: Vec<i64> = sweeps.concat();
            seen.sort_unstable();
            seen.dedup();
            assert_eq!(seen.len(), azimuth_steps as usize);
        }
    }
}
