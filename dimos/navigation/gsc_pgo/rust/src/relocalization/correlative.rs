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

//! A premap fit's evidence relative to its alternatives: Olson's correlative posterior (E. Olson, "Real-Time
//! Correlative Scan Matching", ICRA 2009) over a window of poses around the fit, plus the other candidate places and the
//! all-outlier ("none of these") hypothesis.
//!
//! Every hypothesis scores the same sampled scan points with one truncated quadratic: min(d²/σ², cap), the TLS cost
//! GNC uses (Yang et al., "Graduated Non-Convexity for Robust Spatial Perception", RA-L 2020), cap = χ²₃(p). σ does not
//! come from the hypothesis judged (a wrong fit would widen its own σ until it explains everything): σ² = σ_premap² +
//! σ_live², each map's own between-cloud gap scale, 1.4826 · the median gap of a keyframe's points to its neighbours'
//! submap at their own poses (the MAD scale of a zero-centred residual, Rousseeuw & Croux 1993). A hypothesis's log
//! weight is -½ · (independent overlapping points) · (its mean cost per sample). The window is scored through Olson's
//! rasterized lookup table of the target's distances.

use rayon::prelude::*;

use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::{KdTree, PointCloud};

/// The MAD scale (m) of zero-centred gaps: 1.4826 · their median; None without finite gaps.
pub fn mad_scale(gaps: &[f32]) -> Option<f64> {
    let mut sorted: Vec<f32> = gaps.iter().copied().filter(|g| g.is_finite()).collect();
    if sorted.is_empty() {
        return None;
    }
    sorted.sort_by(f32::total_cmp);
    Some(1.4826 * sorted[sorted.len() / 2] as f64)
}

/// The scale every hypothesis of one fit is weighed under.
#[derive(Clone, Copy, Debug)]
pub struct Scale {
    /// σ (m): both maps' between-cloud gap scales combined.
    pub sigma: f64,
    /// The TLS cap (a gap past cap·σ² counts as an outlier).
    pub cap: f64,
    /// Log weight per unit of mean cost: -½ · the fit's independent overlapping points.
    pub weight: f64,
}

impl Scale {
    /// σ (m), the fit's independent overlapping points and the inlier probability; None for a σ or count of 0.
    pub fn new(sigma: f64, independent: usize, probability: f64) -> Option<Scale> {
        (sigma > 0.0 && independent > 0).then(|| Scale {
            sigma,
            cap: crate::solve::landmarks::chi2_inverse(probability, 3),
            weight: -0.5 * independent as f64,
        })
    }
    /// One sample's cost from its squared gap.
    fn cost_squared(&self, squared: f64) -> f64 {
        (squared / (self.sigma * self.sigma)).min(self.cap)
    }
    /// The log weight of a hypothesis whose samples sit `gaps` from the target.
    pub fn log_weight(&self, gaps: &[f32]) -> f64 {
        self.weight * mean_cost(gaps, self.sigma, self.cap)
    }
    /// The all-outlier hypothesis: every sample at the cap.
    pub fn log_null(&self) -> f64 {
        self.weight * self.cap
    }
}

/// The mean over `gaps` (m) of the TLS cost min(gap²/σ², cap); the cap without gaps.
pub fn mean_cost(gaps: &[f32], sigma: f64, cap: f64) -> f64 {
    if gaps.is_empty() {
        return cap;
    }
    gaps.iter()
        .map(|&g| (g as f64 * g as f64 / (sigma * sigma)).min(cap))
        .sum::<f64>()
        / gaps.len() as f64
}

/// About `count` of `cloud`'s points, evenly strided (the same samples for every hypothesis of one scan).
pub fn samples(cloud: &PointCloud, count: usize) -> PointCloud {
    let step = (cloud.len() / count.max(1)).max(1);
    cloud.iter().step_by(step).copied().collect()
}

/// Each of `points`' distance (m) to its nearest `target` point.
pub fn gaps(points: &[[f32; 3]], target: &KdTree) -> Vec<f32> {
    points
        .iter()
        .map(|p| target.nearest(p).map_or(f32::INFINITY, |(_, d)| d.sqrt()))
        .collect()
}

/// `points` moved by rotation + translation.
pub fn moved(points: &[[f32; 3]], rotation: &Mat3, translation: &Vec3) -> PointCloud {
    points
        .iter()
        .map(|p| {
            let q = mat3::mat_vec(rotation, &[p[0] as f64, p[1] as f64, p[2] as f64]);
            [
                (q[0] + translation[0]) as f32,
                (q[1] + translation[1]) as f32,
                (q[2] + translation[2]) as f32,
            ]
        })
        .collect()
}

/// The window's log weights: poses within `near_radius` of the fit (it included) and those beyond.
#[derive(Clone, Copy, Debug)]
pub struct Window {
    pub log_near: f64,
    pub log_far: f64,
}

/// Olson's rasterized table: each cell's squared distance (m²) from its centre to the nearest target point, up to a cap.
struct Table {
    origin: [f64; 3],
    cell: f64,
    size: [usize; 3],
    squared: Vec<f32>,
    cap_squared: f32,
}

impl Table {
    /// Over `target`'s bounds grown by `cap_distance`, `cell` wide.
    fn build(target: &[[f32; 3]], cell: f64, cap_distance: f64) -> Table {
        let mut low = [f64::INFINITY; 3];
        let mut high = [f64::NEG_INFINITY; 3];
        for p in target {
            for a in 0..3 {
                low[a] = low[a].min(p[a] as f64);
                high[a] = high[a].max(p[a] as f64);
            }
        }
        let origin = low.map(|v| v - cap_distance);
        let size: [usize; 3] = std::array::from_fn(|a| {
            ((high[a] + cap_distance - origin[a]) / cell)
                .ceil()
                .max(0.0) as usize
                + 1
        });
        let cap_squared = (cap_distance * cap_distance) as f32;
        let mut squared = vec![cap_squared; size[0] * size[1] * size[2]];
        let reach = (cap_distance / cell).ceil() as i64;
        let centre = |a: usize, c: i64| origin[a] + (c as f64 + 0.5) * cell;
        for p in target {
            let at: [i64; 3] =
                std::array::from_fn(|a| ((p[a] as f64 - origin[a]) / cell).floor() as i64);
            for i in (at[0] - reach).max(0)..=(at[0] + reach).min(size[0] as i64 - 1) {
                let dx = centre(0, i) - p[0] as f64;
                for j in (at[1] - reach).max(0)..=(at[1] + reach).min(size[1] as i64 - 1) {
                    let dy = centre(1, j) - p[1] as f64;
                    for k in (at[2] - reach).max(0)..=(at[2] + reach).min(size[2] as i64 - 1) {
                        let dz = centre(2, k) - p[2] as f64;
                        let d = (dx * dx + dy * dy + dz * dz) as f32;
                        let index = (i as usize * size[1] + j as usize) * size[2] + k as usize;
                        if d < squared[index] {
                            squared[index] = d;
                        }
                    }
                }
            }
        }
        Table {
            origin,
            cell,
            size,
            squared,
            cap_squared,
        }
    }
    fn squared_at(&self, p: [f64; 3]) -> f64 {
        let mut index = 0usize;
        for ((value, origin), size) in p.iter().zip(self.origin).zip(self.size) {
            let c = ((value - origin) / self.cell).floor();
            if !(c >= 0.0 && c < size as f64) {
                return self.cap_squared as f64;
            }
            index = index * size + c as usize;
        }
        self.squared[index] as f64
    }
}

/// Olson's window around a fit: `fitted` = the samples at the fit (target frame), `origin` = the scan's origin there,
/// `target` the fit's target cloud. Offsets x, y in ±`half_width` and yaw in ±`half_yaw` on a `resolution` grid (yaw: a
/// step moving a sample at the samples' RMS range that much), scored through a table of cells half that wide. Poses
/// whose weight is below the fit's by more than double precision can carry are cut early.
#[allow(clippy::too_many_arguments)]
pub fn window(
    fitted: &[[f32; 3]],
    origin: &Vec3,
    target: &[[f32; 3]],
    scale: &Scale,
    fit_log_weight: f64,
    half_width: f64,
    half_yaw: f64,
    resolution: f64,
    near_radius: f64,
) -> Window {
    let built = std::time::Instant::now();
    let table = Table::build(target, resolution / 2.0, scale.sigma * scale.cap.sqrt());
    let built = built.elapsed().as_secs_f64();
    let around: Vec<[f64; 3]> = fitted
        .iter()
        .map(|p| {
            [
                p[0] as f64 - origin[0],
                p[1] as f64 - origin[1],
                p[2] as f64,
            ]
        })
        .collect();
    let rms = (around
        .iter()
        .map(|p| p[0] * p[0] + p[1] * p[1])
        .sum::<f64>()
        / around.len().max(1) as f64)
        .sqrt();
    let steps = (half_width / resolution).floor() as i64;
    let yaw_step = if rms > 0.0 {
        resolution / rms
    } else {
        half_yaw.max(f64::MIN_POSITIVE)
    };
    let yaw_steps = (half_yaw / yaw_step).floor() as i64;
    let count = ((2 * steps + 1) * (2 * steps + 1) * (2 * yaw_steps + 1)) as f64;
    // a pose this far under the fit (or under none of these, which the result is weighed against too) adds less than
    // one rounding step to the sum, even counted once per pose
    let drop = fit_log_weight.max(scale.log_null()) - count.ln() + f64::EPSILON.ln();
    let per_sample = scale.weight / around.len().max(1) as f64;
    eprintln!(
        "gsc_pgo: window: {} target points, table {:?} cells built in {:.2} s; {} samples, {} x {} x {} poses",
        target.len(),
        table.size,
        built,
        around.len(),
        2 * steps + 1,
        2 * steps + 1,
        2 * yaw_steps + 1
    );
    let rows: Vec<(i64, i64)> = (-yaw_steps..=yaw_steps)
        .flat_map(|a| (-steps..=steps).map(move |i| (a, i)))
        .collect();
    let scored: Vec<(f64, f64)> = rows
        .par_iter()
        .map(|&(a, i)| {
            let (s, c) = (a as f64 * yaw_step).sin_cos();
            let turned: Vec<[f64; 3]> = around
                .iter()
                .map(|p| {
                    [
                        c * p[0] - s * p[1] + origin[0],
                        s * p[0] + c * p[1] + origin[1],
                        p[2],
                    ]
                })
                .collect();
            let (mut near, mut far) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
            let dx = i as f64 * resolution;
            for j in -steps..=steps {
                let dy = j as f64 * resolution;
                // the fit's own pose counts at its exact gaps
                if a == 0 && i == 0 && j == 0 {
                    near = log_add(near, fit_log_weight);
                    continue;
                }
                let mut total = 0.0;
                let mut kept = true;
                for p in &turned {
                    total += per_sample
                        * scale.cost_squared(table.squared_at([p[0] + dx, p[1] + dy, p[2]]));
                    if total < drop {
                        kept = false;
                        break;
                    }
                }
                if !kept {
                    continue;
                }
                if dx.hypot(dy) <= near_radius {
                    near = log_add(near, total);
                } else {
                    far = log_add(far, total);
                }
            }
            (near, far)
        })
        .collect();
    let (mut log_near, mut log_far) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for (n, f) in scored {
        log_near = log_add(log_near, n);
        log_far = log_add(log_far, f);
    }
    Window { log_near, log_far }
}

/// ln(e^a + e^b).
pub fn log_add(a: f64, b: f64) -> f64 {
    let (high, low) = if a >= b { (a, b) } else { (b, a) };
    if high == f64::NEG_INFINITY {
        return high;
    }
    high + (low - high).exp().ln_1p()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box room: the fit's own pose holds nearly all the window's weight, and a scan of nothing loses to none.
    #[test]
    fn a_room_fit_is_unique_and_the_null_takes_a_scan_of_nothing() {
        let mut room = Vec::new();
        for i in 0..80 {
            let t = i as f32 * 0.1;
            room.extend([
                [t, 0.0, 0.5],
                [t, 6.0, 0.5],
                [0.0, t * 0.75, 0.5],
                [8.0, t * 0.75, 0.5],
            ]);
        }
        let tree = KdTree::build(&room, 16);
        let gaps_at_fit: Vec<f32> = gaps(&room, &tree).iter().map(|g| g + 0.02).collect();
        let scale = Scale::new(0.03, 200, 0.95).unwrap();
        let fit = scale.log_weight(&gaps_at_fit);
        let window = window(
            &room,
            &[4.0, 3.0, 0.0],
            &room,
            &scale,
            fit,
            2.0,
            0.05,
            0.1,
            0.5,
        );
        assert!(window.log_far < window.log_near - 10.0);
        assert!(scale.log_null() < fit - 10.0);
        let elsewhere: Vec<f32> = vec![3.0; gaps_at_fit.len()];
        assert!(scale.log_weight(&elsewhere) <= scale.log_null() + 1e-9);
        assert!(mad_scale(&[0.1, 0.2, 0.3]).unwrap() > 0.29);
    }
}
