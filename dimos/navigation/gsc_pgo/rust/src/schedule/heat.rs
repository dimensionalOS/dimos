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

//! Graph change heat, a debounce on the published map: a solve that would move the published pose by `jump` m goes to
//! the map only while jump x heat < `graph_change_heat_limit_m2`; each jump let through adds to the heat, which decays
//! every scan. GNC does not see it: a held solve waits (the newest replaces it) until the heat has cooled enough.

use crate::gsc_pgo::GscPgo;
use crate::mat3;
use crate::solve::adoption::FinishedSolve;

impl GscPgo {
    /// The heat decayed to the current scan.
    fn cooled_heat(&mut self) -> f64 {
        let scans = self.scans_seen.saturating_sub(self.heat_scan);
        self.heat *= self
            .config
            .graph_change_heat_decay_per_scan
            .powi(scans.min(i32::MAX as usize) as i32);
        self.heat_scan = self.scans_seen;
        self.heat
    }
    /// How far a solve moves the published pose: its newest keyframe, solved vs as the map now places it (m).
    fn jump(&self, finished: &FinishedSolve) -> f64 {
        let newest = finished.keyframes - 1;
        mat3::norm(&mat3::sub(
            &finished.solution.positions[newest],
            &self.key_poses.position(newest),
        ))
    }
    /// A finished solve: let through if the heat allows (always at the end of the data), else held as the newest one.
    pub(crate) fn offer_heat(&mut self, finished: FinishedSolve) -> bool {
        let heat = self.cooled_heat();
        let jump = self.jump(&finished);
        if self.adoption_inline || jump * heat < self.config.graph_change_heat_limit_m2 {
            if let Some(older) = self.heat_held.take() {
                self.log_superseded_solve(&older);
            }
            self.heat += jump;
            return self.let_through(finished);
        }
        self.heat_holds += 1;
        if let Some(older) = self.heat_held.replace(finished) {
            self.log_superseded_solve(&older);
        }
        false
    }
    /// Let the held solve through once the heat has cooled for it (every scan; at the end of the data, whatever the heat).
    pub(crate) fn release_heat_held(&mut self) -> bool {
        let Some(held) = self.heat_held.take() else {
            return false;
        };
        let heat = self.cooled_heat();
        let jump = self.jump(&held);
        if self.adoption_inline || jump * heat < self.config.graph_change_heat_limit_m2 {
            self.heat += jump;
            return self.let_through(held);
        }
        self.heat_held = Some(held);
        false
    }
}
