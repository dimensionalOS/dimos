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

//! Commonality (`closure_commonality`): a loop the yank gate rejects alone can still be right when the loops found
//! around it all ask for the same move. Each loop is a string from its new keyframe to where it says that keyframe
//! belongs (start + innovation). On every judged loop, the loops whose new keyframes lie within one mean scan reach of
//! travel form a rolling buffer, and one rigid 6-dof move (Horn's quaternion fit) is fit to all their strings. They are
//! judged as one hypothesis, "all right": the yank of the shared move is charged once (`yank_gate::place_cost` at the
//! newest loop), and paid with the buffer's own evidence plus the commonality bonus, all in yank units. The bonus is
//! positive only: each loop adds max(0, how much likelier its far end is under the others' shared move, missing only
//! by what a right loop can, than as an unrelated point among the others' far ends). When the buffer pays, every loop
//! with a positive share goes to GNC (once), and GNC still has the final say.
//!
//! Assumes the loops are independent. Loops in one scan reach share lidar scans, so their evidence and agreement are
//! partly the same data counted again. If that matters: (practical) estimate each loop's scan overlap with the others
//! from local movement and scan range and discount its share by it; (strict) skip loops until one uses none of the
//! scans, start or end, already counted; (aggressive) take local odometry as right, bound all used lidar points with
//! polygons, and treat a loop whose clouds fall inside as dependent.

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

/// Running sums of a set of strings: count, start sum, end sum, sum of start x end (outer), sum of end x end (outer).
/// Removing one string is a subtraction, so a fit to "all but one" costs the same as one fit: O(1), not O(set).
#[derive(Clone, Copy, Default)]
struct Sums {
    n: f64,
    starts: Vec3,
    ends: Vec3,
    cross: Mat3,
    end_square: Mat3,
}

fn outer(a: &Vec3, b: &Vec3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| a[i] * b[j]))
}

fn scale_mat(m: &Mat3, k: f64) -> Mat3 {
    m.map(|row| row.map(|x| x * k))
}

impl Sums {
    fn of(starts: &[Vec3], ends: &[Vec3]) -> Sums {
        starts
            .iter()
            .zip(ends)
            .fold(Sums::default(), |sums, (s, e)| sums.with(s, e, 1.0))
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
        let s = mat3::sub_mat(&self.cross, &scale_mat(&outer(&sc, &ec), self.n));
        let (xx, xy, xz, yx, yy, yz, zx, zy, zz) = (
            s[0][0], s[0][1], s[0][2], s[1][0], s[1][1], s[1][2], s[2][0], s[2][1], s[2][2],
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
fn log_normal(e: &Vec3, covariance: &Mat3) -> f64 {
    match mat3::inverse(covariance) {
        Some(inverse) => {
            let ie = mat3::mat_vec(&inverse, e);
            -0.5 * (e[0] * ie[0] + e[1] * ie[1] + e[2] * ie[2] + mat3::det(covariance).ln())
        }
        None => f64::NEG_INFINITY,
    }
}

/// Per loop: ln N(its end; the others' shared move of its start, `noise`) - ln N(its end; the others' ends' mean and
/// covariance + `noise`), what its end gains from agreeing with the others (yank units). Needs 3 others. O(n): each
/// "others" is the whole set's sums minus that loop's.
pub(crate) fn member_shares(starts: &[Vec3], ends: &[Vec3], noise: &Mat3) -> Vec<f64> {
    let n = starts.len();
    if n < 4 {
        return vec![f64::NEG_INFINITY; n];
    }
    let all = Sums::of(starts, ends);
    (0..n)
        .map(|i| {
            let others = all.with(&starts[i], &ends[i], -1.0);
            let (rotation, translation) = others.rigid_fit();
            let (_, mean) = others.centroids();
            let spread = mat3::add_mat(&others.end_spread(), noise);
            let predicted = mat3::add(&mat3::mat_vec(&rotation, &starts[i]), &translation);
            log_normal(&mat3::sub(&ends[i], &predicted), noise)
                - log_normal(&mat3::sub(&ends[i], &mean), &spread)
        })
        .collect()
}

impl GscPgo {
    /// Commonality's passes, committed loops, wall seconds, and each judged loop's wall seconds (`closure_commonality`).
    pub fn commonality_stats(&self) -> (usize, usize, f64, &[f32], &[u32]) {
        let c = &self.commonality;
        (
            c.passes,
            c.committed_total,
            c.seconds,
            &c.call_seconds,
            &c.call_buffer,
        )
    }
    /// Keyframe `k`'s odometry path length from the first keyframe (m).
    fn commonality_arc(&mut self, k: usize) -> f64 {
        let arc = &mut self.commonality.arc;
        while arc.len() <= k {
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
        arc[k]
    }
    /// A judged loop (accepted, or yank-rejected with its single fit's `measurement`) through commonality, before
    /// `record_search` keeps `diag`: returns the buffer's loops to commit if it now pays for its shared move.
    pub(crate) fn commonality_admit(
        &mut self,
        diag: &ClosureCandidateDiag,
        measurement: Option<(Mat3, Vec3, f64, Noise)>,
    ) -> Vec<Judged> {
        let passed = diag.outcome == "accepted";
        if !(passed || (diag.outcome == "yank_confidence_reject" && measurement.is_some()))
            || !diag.innovation.iter().all(|x| x.is_finite())
        {
            return Vec::new();
        }
        let started = std::time::Instant::now();
        let reach = self.mean_reach();
        let arc = self.commonality_arc(diag.source_id);
        // what a right loop's end can miss the shared move by: the map grid's quantization plus the odometry error
        // estimate's drift over one scan reach of travel (the buffer's span), per axis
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
            .is_some_and(|j| j.arc < commonality.furthest_arc - reach)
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
            .filter(|&j| arc - commonality.buffer[j].arc <= reach)
            .collect();
        let mut out = Vec::new();
        if window.len() >= 4 {
            let starts: Vec<Vec3> = window
                .iter()
                .map(|&j| commonality.buffer[j].start)
                .collect();
            let ends: Vec<Vec3> = window.iter().map(|&j| commonality.buffer[j].end).collect();
            let shares = member_shares(&starts, &ends, &noise);
            let bonus: f64 = shares.iter().map(|s| s.max(0.0)).sum();
            let evidence: f64 = window.iter().map(|&j| commonality.buffer[j].evidence).sum();
            // the shared move's yank, charged once, at the newest loop
            let (rotation, translation) = rigid_fit(&starts, &ends);
            let newest = commonality.buffer.back().expect("just pushed");
            let start = newest.start;
            let moved = mat3::sub(
                &mat3::add(&mat3::mat_vec(&rotation, &start), &translation),
                &start,
            );
            let z = crate::yank_gate::yank_stdevs(&moved, &newest.covariance);
            let bar = crate::yank_gate::place_cost(&self.config, z, newest.keep_rate);
            if evidence + bonus >= bar {
                commonality.passes += 1;
                for (&j, &share) in window.iter().zip(&shares) {
                    let member = &mut commonality.buffer[j];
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
            .map(|s| mat3::add(&mat3::mat_vec(&rotation, s), &shift))
            .collect();
        let (r, t) = rigid_fit(&starts, &ends);
        for i in 0..3 {
            assert!((t[i] - shift[i]).abs() < 1e-9);
            for j in 0..3 {
                assert!((r[i][j] - rotation[i][j]).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn leave_one_out_sums_match_refitting_the_others() {
        let starts: Vec<Vec3> = (0..9)
            .map(|i| {
                [
                    300.0 + i as f64 * 1.3,
                    -120.0 + (i * i) as f64 * 0.2,
                    0.1 * i as f64,
                ]
            })
            .collect();
        let ends: Vec<Vec3> = starts
            .iter()
            .enumerate()
            .map(|(i, s)| {
                [
                    s[0] + 40.0 + 0.3 * (i % 2) as f64,
                    s[1] - 12.0,
                    s[2] + 0.05 * i as f64,
                ]
            })
            .collect();
        for i in 0..starts.len() {
            let (s, e): (Vec<Vec3>, Vec<Vec3>) = (0..starts.len())
                .filter(|&j| j != i)
                .map(|j| (starts[j], ends[j]))
                .unzip();
            let direct = Sums::of(&s, &e).rigid_fit();
            let removed = Sums::of(&starts, &ends)
                .with(&starts[i], &ends[i], -1.0)
                .rigid_fit();
            for a in 0..3 {
                assert!((direct.1[a] - removed.1[a]).abs() < 1e-6);
                for b in 0..3 {
                    assert!((direct.0[a][b] - removed.0[a][b]).abs() < 1e-9);
                }
            }
        }
    }

    /// Worst-case cost of one judged loop's scoring: `cargo test --release --lib commonality_cost -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn commonality_cost() {
        let noise = [[1e-3, 0.0, 0.0], [0.0, 1e-3, 0.0], [0.0, 0.0, 1e-3]];
        for n in [8usize, 32, 128, 512] {
            let starts: Vec<Vec3> = (0..n)
                .map(|i| [i as f64 * 0.1, (i % 7) as f64, 0.0])
                .collect();
            let ends: Vec<Vec3> = starts
                .iter()
                .enumerate()
                .map(|(i, s)| [s[0] + 40.0, s[1] + (i % 3) as f64, 0.1])
                .collect();
            let started = std::time::Instant::now();
            let rounds = 200;
            for _ in 0..rounds {
                std::hint::black_box(member_shares(&starts, &ends, &noise));
                std::hint::black_box(rigid_fit(&starts, &ends));
            }
            println!(
                "buffer {n}: {:.3} ms per judged loop",
                started.elapsed().as_secs_f64() * 1e3 / rounds as f64
            );
        }
    }

    #[test]
    fn parallel_strings_share_and_a_spiderweb_does_not() {
        let noise = [[1e-3, 0.0, 0.0], [0.0, 1e-3, 0.0], [0.0, 0.0, 1e-3]];
        let starts: Vec<Vec3> = (0..8)
            .map(|i| [i as f64, 0.1 * (i % 3) as f64, 0.0])
            .collect();
        let bundle: Vec<Vec3> = starts
            .iter()
            .map(|s| mat3::add(s, &[0.0, 30.0, 0.0]))
            .collect();
        assert!(member_shares(&starts, &bundle, &noise)
            .iter()
            .all(|&s| s > 0.0));
        let web: Vec<Vec3> = (0..8)
            .map(|i| {
                [
                    37.0 * ((i * 7) % 5) as f64,
                    -23.0 * ((i * 3) % 4) as f64,
                    0.0,
                ]
            })
            .collect();
        assert!(member_shares(&starts, &web, &noise)
            .iter()
            .all(|&s| s <= 0.0));
    }
}
