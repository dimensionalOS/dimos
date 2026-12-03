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

//! A closure that passed every gate, committed for the next solve.

use crate::diagnostics::ClosureLatency;
use crate::keyframes::planar;
use crate::mat3::{Mat3, Vec3};
use crate::solve::Noise;
use crate::state::GscPgo;

/// A closure that passed every gate: relative pose (source in the target's frame), ICP fitness, newest solve's verdict.
#[derive(Clone, Copy)]
pub struct CommittedClosure {
    pub source_id: usize,
    pub target_id: usize,
    pub rotation_offset: Mat3,
    pub translation_offset: Vec3,
    /// The fit's inliers' mean squared distance (m², `IcpResult::inlier_mean_square`), for records.
    pub score: f64,
    /// The measurement's noise in `Edge` order, as the solve weighs it.
    pub noise: Noise,
    /// 1 kept, 0 rejected by the newest applied solve; NaN until a solve has judged it.
    pub gnc_weight: f64,
}

impl GscPgo {
    /// Commit a closure known only by a scalar variance `score` (m², > 0) on every component, e.g. from a record without
    /// the fit's covariance; the next `update` starts a solve with it.
    pub fn commit_closure(
        &mut self,
        source_id: usize,
        target_id: usize,
        rotation_offset: Mat3,
        translation_offset: Vec3,
        score: f64,
    ) {
        let noise = Noise::isotropic(score).expect("a committed closure's variance is positive");
        self.commit_closure_with_noise(
            source_id,
            target_id,
            rotation_offset,
            translation_offset,
            score,
            noise,
        );
    }

    /// Commit a closure that passed every gate, at its fit's `noise`; the next `update` starts a solve with it.
    pub fn commit_closure_with_noise(
        &mut self,
        source_id: usize,
        target_id: usize,
        rotation_offset: Mat3,
        translation_offset: Vec3,
        score: f64,
        noise: Noise,
    ) {
        // a closure committed directly (no search) has no search confidence or yank recorded
        let (fit_confidence, yank_stdevs) =
            self.committed_stats.take().unwrap_or((f64::NAN, f64::NAN));
        let (rotation_offset, translation_offset) = if self.config.planar_pose_graph {
            planar(&rotation_offset, &translation_offset)
        } else {
            (rotation_offset, translation_offset)
        };
        self.committed_closures.push(crate::store::ClosureFixed {
            source_id,
            target_id,
            rotation_offset,
            translation_offset,
            score,
            noise,
            fit_confidence,
            yank_stdevs,
        });
        self.new_closure = true;
        self.closure_latency.push(ClosureLatency {
            commit: (self.scans_seen, self.newest_scan_time()),
            gnc: None,
            gnc_kept: None,
        });
    }
}
