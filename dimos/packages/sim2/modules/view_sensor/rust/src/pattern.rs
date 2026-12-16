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

//! Scan patterns: the unit sensor-frame direction of each global point index, as dimos.simulation.sensors' patterns compute them.

use crate::shapes::Vec3;
use std::f64::consts::PI;

pub enum Pattern {
    /// A spinning fan (AiryPattern): every beam fires at each of `azimuth_steps` steps a turn.
    Spinning {
        elevation: Vec<f64>,
        azimuth_offset: Vec<f64>,
        azimuth_steps: u64,
    },
    /// A rosette fitted as a harmonic series (Mid360Pattern): `channels` points fire together each group.
    Harmonic {
        point_rate: f64,
        channels: usize,
        freq_fast: f64,
        freq_slow: f64,
        order_fast: usize,
        order_slow: usize,
        /// Each series term's power of the fast and of the slow (offset by order_slow) rotation.
        m_idx: Vec<usize>,
        q_idx: Vec<usize>,
        /// Each term's complex coefficients, channels x 3 of them.
        folded: Vec<Vec<(f64, f64)>>,
    },
}

fn mul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

/// The powers 0..=order of a unit rotation, by repeated products as numpy's cumprod takes them.
fn powers(rotation: (f64, f64), order: usize) -> Vec<(f64, f64)> {
    let mut out = vec![(1.0, 0.0)];
    for _ in 0..order {
        out.push(mul(*out.last().unwrap(), rotation));
    }
    out
}

impl Pattern {
    /// Directions of global point indices k0 .. k0 + n.
    pub fn directions(&self, k0: u64, n: usize) -> Vec<Vec3> {
        match self {
            Pattern::Spinning {
                elevation,
                azimuth_offset,
                azimuth_steps,
            } => {
                let beams = elevation.len() as u64;
                let fans: Vec<(f64, f64)> =
                    elevation.iter().map(|el| (el.cos(), el.sin())).collect();
                (k0..k0 + n as u64)
                    .map(|k| {
                        let beam = (k % beams) as usize;
                        let azimuth = 2.0 * PI * (k / beams) as f64 / *azimuth_steps as f64
                            + azimuth_offset[beam];
                        let (cos_el, sin_el) = fans[beam];
                        let (sin_az, cos_az) = azimuth.sin_cos();
                        [cos_el * cos_az, -cos_el * sin_az, sin_el]
                    })
                    .collect()
            }
            Pattern::Harmonic {
                point_rate,
                channels,
                freq_fast,
                freq_slow,
                order_fast,
                order_slow,
                m_idx,
                q_idx,
                folded,
            } => {
                if n == 0 {
                    return Vec::new();
                }
                let channels64 = *channels as u64;
                let (g0, g1) = (k0 / channels64, (k0 + n as u64 - 1) / channels64);
                let group_rate = point_rate / *channels as f64;
                let mut out = Vec::with_capacity((g1 - g0 + 1) as usize * channels);
                for group in g0..=g1 {
                    let t = group as f64 / group_rate;
                    let (fast, slow) = (2.0 * PI * freq_fast * t, 2.0 * PI * freq_slow * t);
                    let fast_pow = powers((fast.cos(), fast.sin()), *order_fast);
                    let slow_pos = powers((slow.cos(), slow.sin()), *order_slow);
                    // Powers -order_slow ..= order_slow: the negative ones conjugate the positive.
                    let slow_pow: Vec<(f64, f64)> = (1..=*order_slow)
                        .rev()
                        .map(|q| (slow_pos[q].0, -slow_pos[q].1))
                        .chain(slow_pos.iter().copied())
                        .collect();
                    let mut sums = vec![0.0; channels * 3];
                    for (term, coefficients) in folded.iter().enumerate() {
                        let harmonic = mul(fast_pow[m_idx[term]], slow_pow[q_idx[term]]);
                        for (sum, coefficient) in sums.iter_mut().zip(coefficients) {
                            *sum += harmonic.0 * coefficient.0 - harmonic.1 * coefficient.1;
                        }
                    }
                    for point in sums.as_chunks::<3>().0 {
                        let norm =
                            (point[0] * point[0] + point[1] * point[1] + point[2] * point[2])
                                .sqrt();
                        out.push([point[0] / norm, point[1] / norm, point[2] / norm]);
                    }
                }
                let skip = (k0 - g0 * channels64) as usize;
                out.drain(..skip);
                out.truncate(n);
                out
            }
        }
    }
}
