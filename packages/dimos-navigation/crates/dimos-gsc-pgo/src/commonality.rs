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

//! Commonality (`closure_commonality`): yank-rejected loops within one scan reach that ask for the same rigid move are judged as one (yank charged once, paid with their evidence plus agreement; shared scans make it partly double-counted).

use std::collections::VecDeque;

use crate::diagnostics::{ClosureCandidateDiag, ClosureEdgeState};
use crate::mat3::{self, Mat3, Vec3};
use crate::solve::Noise;
use crate::state::GscPgo;

/// A judged loop in the rolling buffer.
#[derive(Clone, Debug)]
pub(crate) struct Judged {
    /// Its record in `closure_diagnostics`.
    diagnostic: usize,
    source_id: usize,
    target_id: usize,
    /// Its new keyframe's odometry path length from the first keyframe (m).
    arc: f64,
    /// Its new keyframe (graph, m) and where the loop says it belongs (start + innovation).
    start: Vec3,
    end: Vec3,
    /// Its single scan's evidence (yank units), yank covariance (graph's plus the closure's translation, m²), keep rate and confidence.
    evidence: f64,
    covariance: Mat3,
    keep_rate: f64,
    confidence: f64,
    /// The single fit's measurement for a rejected loop, to commit it later (None for one the gate passed).
    measurement: Option<(Mat3, Vec3, f64, Noise)>,
    in_gnc: bool,
}

/// The loops of the last scan reach of travel.
#[derive(Default)]
pub struct Commonality {
    buffer: VecDeque<Judged>,
    furthest_arc: f64,
    arc: Vec<f64>,
    pub(crate) passes: usize,
    pub(crate) committed_total: usize,
    /// Wall seconds in commonality, in all and per judged loop (diagnostics only; no decision reads them).
    pub(crate) seconds: f64,
    pub(crate) call_seconds: Vec<f32>,
    pub(crate) call_buffer: Vec<u32>,
}

/// Running sums of a set of strings, so a fit to "all but one" is a subtraction: O(1), not O(set).
#[derive(Clone, Copy, Default)]
struct Sums {
    n: f64,
    starts: Vec3,
    ends: Vec3,
    cross: Mat3,
    end_square: Mat3,
}

fn outer(left: &Vec3, right: &Vec3) -> Mat3 {
    std::array::from_fn(|row| std::array::from_fn(|column| left[row] * right[column]))
}

fn scale_mat(matrix: &Mat3, scalar: f64) -> Mat3 {
    matrix.map(|row| row.map(|value| value * scalar))
}

impl Sums {
    fn of(starts: &[Vec3], ends: &[Vec3]) -> Sums {
        starts
            .iter()
            .zip(ends)
            .fold(Sums::default(), |sums, (start, end)| {
                sums.with(start, end, 1.0)
            })
    }
    fn with(self, start: &Vec3, end: &Vec3, sign: f64) -> Sums {
        Sums {
            n: self.n + sign,
            starts: mat3::add(&self.starts, &mat3::scale(start, sign)),
            ends: mat3::add(&self.ends, &mat3::scale(end, sign)),
            cross: mat3::add_mat(&self.cross, &outer(start, &mat3::scale(end, sign))),
            end_square: mat3::add_mat(&self.end_square, &outer(end, &mat3::scale(end, sign))),
        }
    }
    fn centroids(&self) -> (Vec3, Vec3) {
        (
            mat3::scale(&self.starts, 1.0 / self.n),
            mat3::scale(&self.ends, 1.0 / self.n),
        )
    }
    /// The ends' covariance about their mean.
    fn end_spread(&self) -> Mat3 {
        let (_, ec) = self.centroids();
        mat3::sub_mat(&scale_mat(&self.end_square, 1.0 / self.n), &outer(&ec, &ec))
    }
    /// Least-squares rotation and translation taking the starts onto the ends (Horn 1987, closed-form unit quaternion).
    fn rigid_fit(&self) -> (Mat3, Vec3) {
        let (sc, ec) = self.centroids();
        let cross_covariance = mat3::sub_mat(&self.cross, &scale_mat(&outer(&sc, &ec), self.n));
        let (xx, xy, xz, yx, yy, yz, zx, zy, zz) = (
            cross_covariance[0][0],
            cross_covariance[0][1],
            cross_covariance[0][2],
            cross_covariance[1][0],
            cross_covariance[1][1],
            cross_covariance[1][2],
            cross_covariance[2][0],
            cross_covariance[2][1],
            cross_covariance[2][2],
        );
        let horn = [
            [xx + yy + zz, yz - zy, zx - xz, xy - yx],
            [yz - zy, xx - yy - zz, xy + yx, zx + xz],
            [zx - xz, xy + yx, -xx + yy - zz, yz + zy],
            [xy - yx, zx + xz, yz + zy, -xx - yy + zz],
        ];
        // eigenvalues ascending, eigenvectors in columns: the largest one's is the quaternion [w, x, y, z]
        let (_, vectors) = mat3::jacobi_eigen::<4>(horn);
        let rotation =
            mat3::rotation_from_quat(&[vectors[0][3], vectors[1][3], vectors[2][3], vectors[3][3]]);
        (rotation, mat3::sub(&ec, &mat3::mat_vec(&rotation, &sc)))
    }
}

/// Least-squares rotation and translation taking `starts` onto `ends` (`Sums::rigid_fit`).
pub(crate) fn rigid_fit(starts: &[Vec3], ends: &[Vec3]) -> (Mat3, Vec3) {
    Sums::of(starts, ends).rigid_fit()
}

/// ln N(e; 0, covariance) up to the constant both sides of a comparison share.
fn log_normal(error: &Vec3, covariance: &Mat3) -> f64 {
    match mat3::inverse(covariance) {
        Some(inverse) => {
            let ie = mat3::mat_vec(&inverse, error);
            -0.5 * (error[0] * ie[0]
                + error[1] * ie[1]
                + error[2] * ie[2]
                + mat3::det(covariance).ln())
        }
        None => f64::NEG_INFINITY,
    }
}

/// Per loop: the log likelihood its end gains from the others' shared move over their ends' spread (yank units); needs 3 others.
pub(crate) fn member_shares(starts: &[Vec3], ends: &[Vec3], noise: &Mat3) -> Vec<f64> {
    let member_count = starts.len();
    if member_count < 4 {
        return vec![f64::NEG_INFINITY; member_count];
    }
    let all = Sums::of(starts, ends);
    (0..member_count)
        .map(|member| {
            let others = all.with(&starts[member], &ends[member], -1.0);
            let (rotation, translation) = others.rigid_fit();
            let (_, mean) = others.centroids();
            let spread = mat3::add_mat(&others.end_spread(), noise);
            let predicted = mat3::add(&mat3::mat_vec(&rotation, &starts[member]), &translation);
            log_normal(&mat3::sub(&ends[member], &predicted), noise)
                - log_normal(&mat3::sub(&ends[member], &mean), &spread)
        })
        .collect()
}

impl GscPgo {
    /// Commonality's passes, committed loops, wall seconds, and each judged loop's wall seconds (`closure_commonality`).
    pub fn commonality_stats(&self) -> (usize, usize, f64, &[f32], &[u32]) {
        let commonality = &self.commonality;
        (
            commonality.passes,
            commonality.committed_total,
            commonality.seconds,
            &commonality.call_seconds,
            &commonality.call_buffer,
        )
    }
    /// A keyframe's odometry path length from the first keyframe (m).
    fn commonality_arc(&mut self, keyframe: usize) -> f64 {
        let arc = &mut self.commonality.arc;
        while arc.len() <= keyframe {
            let next = arc.len();
            let step = match next {
                0 => 0.0,
                _ => mat3::norm(&mat3::sub(
                    &self.key_poses.fixed(next).translation_local,
                    &self.key_poses.fixed(next - 1).translation_local,
                )),
            };
            arc.push(arc.last().copied().unwrap_or(0.0) + step);
        }
        arc[keyframe]
    }
    /// A judged loop through commonality: returns the buffer's loops to commit if it now pays for its shared move.
    pub(crate) fn commonality_admit(
        &mut self,
        diag: &ClosureCandidateDiag,
        measurement: Option<(Mat3, Vec3, f64, Noise)>,
    ) -> Vec<Judged> {
        let passed = diag.outcome == "accepted";
        if !(passed || (diag.outcome == "yank_confidence_reject" && measurement.is_some()))
            || !diag
                .innovation
                .iter()
                .all(|component| component.is_finite())
        {
            return Vec::new();
        }
        let started = std::time::Instant::now();
        let reach = self.mean_reach();
        let arc = self.commonality_arc(diag.source_id);
        // a right loop's per-axis miss: grid quantization plus the odometry error estimate's drift over one scan reach
        let xy_drift = self.odometry_error_estimate_for_next_run().0[0][0];
        let variance = self.config.submap_resolution.powi(2) / 12.0 + xy_drift.powi(2) * reach;
        let noise = [
            [variance, 0.0, 0.0],
            [0.0, variance, 0.0],
            [0.0, 0.0, variance],
        ];
        let commonality = &mut self.commonality;
        commonality.furthest_arc = commonality.furthest_arc.max(arc);
        while commonality
            .buffer
            .front()
            .is_some_and(|oldest| oldest.arc < commonality.furthest_arc - reach)
        {
            commonality.buffer.pop_front();
        }
        commonality.buffer.push_back(Judged {
            diagnostic: self.closure_diagnostics.len(),
            source_id: diag.source_id,
            target_id: diag.target_id as usize,
            arc,
            start: diag.source_xyz,
            end: mat3::add(&diag.source_xyz, &diag.innovation),
            evidence: diag.likelihood_ratio.max(0.0),
            covariance: mat3::add_mat(
                &diag.innovation_covariance,
                &diag.closure_translation_covariance,
            ),
            keep_rate: diag.keep_rate,
            confidence: diag.confidence,
            measurement,
            in_gnc: passed,
        });
        let window: Vec<usize> = (0..commonality.buffer.len())
            .filter(|&buffer_index| arc - commonality.buffer[buffer_index].arc <= reach)
            .collect();
        let mut out = Vec::new();
        if window.len() >= 4 {
            let starts: Vec<Vec3> = window
                .iter()
                .map(|&buffer_index| commonality.buffer[buffer_index].start)
                .collect();
            let ends: Vec<Vec3> = window
                .iter()
                .map(|&buffer_index| commonality.buffer[buffer_index].end)
                .collect();
            let shares = member_shares(&starts, &ends, &noise);
            let bonus: f64 = shares.iter().map(|share| share.max(0.0)).sum();
            let evidence: f64 = window
                .iter()
                .map(|&buffer_index| commonality.buffer[buffer_index].evidence)
                .sum();
            // the shared move's yank, charged once, at the newest loop
            let (rotation, translation) = rigid_fit(&starts, &ends);
            let newest = commonality.buffer.back().expect("just pushed");
            let start = newest.start;
            let moved = mat3::sub(
                &mat3::add(&mat3::mat_vec(&rotation, &start), &translation),
                &start,
            );
            let deviation = crate::yank_gate::yank_stdevs(&moved, &newest.covariance);
            let bar = crate::yank_gate::place_cost(&self.config, deviation, newest.keep_rate);
            if evidence + bonus >= bar {
                commonality.passes += 1;
                for (&buffer_index, &share) in window.iter().zip(&shares) {
                    let member = &mut commonality.buffer[buffer_index];
                    if share > 0.0 && !member.in_gnc && member.measurement.is_some() {
                        member.in_gnc = true;
                        out.push(member.clone());
                    }
                }
                commonality.committed_total += out.len();
            }
        }
        let seconds = started.elapsed().as_secs_f64();
        commonality.seconds += seconds;
        commonality.call_seconds.push(seconds as f32);
        commonality.call_buffer.push(window.len() as u32);
        let costs = &self.config.deterministic_config;
        let estimate = costs.commonality_scans_fixed_overhead
            + costs.commonality_scans_per_buffer_loop * window.len() as f64;
        self.record_job_ratio(
            "commonality",
            seconds,
            estimate,
            vec![("buffer_loops", window.len() as f64)],
        );
        out
    }
    /// Commit a loop commonality admitted like any closure that passed the gate.
    pub(crate) fn commit_common(&mut self, member: Judged) {
        let Some((rotation, translation, score, noise)) = member.measurement else {
            return;
        };
        self.closure_diagnostics[member.diagnostic].commonality_committed = true;
        let confidence = member.confidence.clamp(0.0, 1.0);
        self.push_edge(
            member.source_id,
            member.target_id,
            ClosureEdgeState::Committed,
            confidence,
            f64::NAN,
        );
        self.committed_stats = Some((confidence, f64::NAN));
        self.commit_closure_with_noise(
            member.source_id,
            member.target_id,
            rotation,
            translation,
            score,
            noise,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rigid_fit_recovers_a_turn_and_shift() {
        let rotation = mat3::rotation_from_quat(&[0.9, 0.1, -0.2, 0.3]);
        let shift = [4.0, -2.0, 0.5];
        let starts: Vec<Vec3> = vec![
            [0.0, 0.0, 0.0],
            [3.0, 1.0, 0.0],
            [1.0, 4.0, 1.0],
            [-2.0, 2.0, 3.0],
            [5.0, -1.0, 2.0],
        ];
        let ends: Vec<Vec3> = starts
            .iter()
            .map(|start| mat3::add(&mat3::mat_vec(&rotation, start), &shift))
            .collect();
        let (fitted_rotation, fitted_translation) = rigid_fit(&starts, &ends);
        for row in 0..3 {
            assert!((fitted_translation[row] - shift[row]).abs() < 1e-9);
            for column in 0..3 {
                assert!((fitted_rotation[row][column] - rotation[row][column]).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn leave_one_out_sums_match_refitting_the_others() {
        let starts: Vec<Vec3> = (0..9)
            .map(|index| {
                [
                    300.0 + index as f64 * 1.3,
                    -120.0 + (index * index) as f64 * 0.2,
                    0.1 * index as f64,
                ]
            })
            .collect();
        let ends: Vec<Vec3> = starts
            .iter()
            .enumerate()
            .map(|(index, start)| {
                [
                    start[0] + 40.0 + 0.3 * (index % 2) as f64,
                    start[1] - 12.0,
                    start[2] + 0.05 * index as f64,
                ]
            })
            .collect();
        for left_out in 0..starts.len() {
            let (others_starts, others_ends): (Vec<Vec3>, Vec<Vec3>) = (0..starts.len())
                .filter(|&index| index != left_out)
                .map(|index| (starts[index], ends[index]))
                .unzip();
            let direct = Sums::of(&others_starts, &others_ends).rigid_fit();
            let removed = Sums::of(&starts, &ends)
                .with(&starts[left_out], &ends[left_out], -1.0)
                .rigid_fit();
            for row in 0..3 {
                assert!((direct.1[row] - removed.1[row]).abs() < 1e-6);
                for column in 0..3 {
                    assert!((direct.0[row][column] - removed.0[row][column]).abs() < 1e-9);
                }
            }
        }
    }

    /// Worst-case cost of one judged loop's scoring: `cargo test --release --lib commonality_cost -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn commonality_cost() {
        let noise = [[1e-3, 0.0, 0.0], [0.0, 1e-3, 0.0], [0.0, 0.0, 1e-3]];
        for buffer_size in [8usize, 32, 128, 512] {
            let starts: Vec<Vec3> = (0..buffer_size)
                .map(|index| [index as f64 * 0.1, (index % 7) as f64, 0.0])
                .collect();
            let ends: Vec<Vec3> = starts
                .iter()
                .enumerate()
                .map(|(index, start)| [start[0] + 40.0, start[1] + (index % 3) as f64, 0.1])
                .collect();
            let started = std::time::Instant::now();
            let rounds = 200;
            for _ in 0..rounds {
                std::hint::black_box(member_shares(&starts, &ends, &noise));
                std::hint::black_box(rigid_fit(&starts, &ends));
            }
            println!(
                "buffer {buffer_size}: {:.3} ms per judged loop",
                started.elapsed().as_secs_f64() * 1e3 / rounds as f64
            );
        }
    }

    #[test]
    fn parallel_strings_share_and_a_spiderweb_does_not() {
        let noise = [[1e-3, 0.0, 0.0], [0.0, 1e-3, 0.0], [0.0, 0.0, 1e-3]];
        let starts: Vec<Vec3> = (0..8)
            .map(|index| [index as f64, 0.1 * (index % 3) as f64, 0.0])
            .collect();
        let bundle: Vec<Vec3> = starts
            .iter()
            .map(|start| mat3::add(start, &[0.0, 30.0, 0.0]))
            .collect();
        assert!(member_shares(&starts, &bundle, &noise)
            .iter()
            .all(|&share| share > 0.0));
        let web: Vec<Vec3> = (0..8)
            .map(|index| {
                [
                    37.0 * ((index * 7) % 5) as f64,
                    -23.0 * ((index * 3) % 4) as f64,
                    0.0,
                ]
            })
            .collect();
        assert!(member_shares(&starts, &web, &noise)
            .iter()
            .all(|&share| share <= 0.0));
    }
}
