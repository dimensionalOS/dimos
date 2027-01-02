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

//! Diagnostics only: keyframe k fit onto k - 1 by the closure ICP, to compare alignment error with the fit's covariance.

use crate::candidates::proposal::ClosureProposal;
use crate::closure_check::connection_fit::{closure_noise, icp_thinned, IcpParams};
use crate::diagnostics::ClosureCandidateDiag;
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::KdTree;
use crate::solve::Mat6;
use crate::state::GscPgo;

/// Keyframe `source` fit onto `source - 1`: measured relative pose (closure edge form), its covariance, iterations and stop.
pub struct NeighbourFit {
    pub source: usize,
    pub rotation: Mat3,
    pub translation: Vec3,
    pub covariance: Mat6,
    pub converged: bool,
    pub source_points: usize,
    pub target_points: usize,
    /// The fit's structure (`connection_fit::fit_structure`), when `Config::fit_structure_diagnostics` is on.
    pub structure: Option<crate::closure_check::connection_fit::FitStructure>,
}

impl GscPgo {
    /// The neighbour fit of keyframe `source` (>= 1), or None when either cloud is missing or the fit has no covariance.
    pub fn neighbour_fit(&mut self, source: usize) -> Option<NeighbourFit> {
        if source == 0 || source >= self.key_poses.len() {
            return None;
        }
        let pose = self.key_poses.get(source);
        self.waiting_proposal = Some(ClosureProposal {
            diag: ClosureCandidateDiag::new(source, pose.time, pose.translation_global),
            target_idx: source - 1,
            seed_yaw: None,
            similarity: 0.0,
            look_alikes: Default::default(),
            landmark_pair: None,
        });
        let mut search = self.begin_closure_search()?;
        search.prepare_for_diagnostics();
        // seeded where the graph (here the odometry between neighbours) puts it: no correction
        let source_cloud = search.stacked_cloud(std::iter::once(source));
        let target_cloud = search.stacked_cloud(std::iter::once(source - 1));
        if source_cloud.is_empty() || target_cloud.is_empty() {
            return None;
        }
        let tree = KdTree::build(&target_cloud, search.config.kd_tree_leaf_points);
        // the clouds' surface thickness, which sets the inlier distance, as the single fit measures it
        let samples = search.config.closure_likelihood_width_samples;
        let source_tree = KdTree::build(&source_cloud, search.config.kd_tree_leaf_points);
        let thickness = [
            crate::closure_check::connection_fit::noise_and_spacing(
                &source_cloud,
                &source_tree,
                samples,
            )
            .0,
            crate::closure_check::connection_fit::noise_and_spacing(&target_cloud, &tree, samples)
                .0,
        ];
        search
            .surface_variance
            .set(thickness[0].powi(2) + thickness[1].powi(2));
        let grid = search.single_fit_target_grid();
        let inliers = search.inlier_squared_distance(grid);
        let params = IcpParams {
            max_iterations: search.config.closure_icp_max_iterations as usize,
            max_correspondence_distance: search.seed_correspondence_distance(),
            inlier_squared_distance: inliers,
            point_to_plane: search.config.closure_icp_point_to_plane,
            settled_motion: search.grid_resolution(grid),
        };
        let icp = icp_thinned(
            &source_cloud,
            &target_cloud,
            &tree,
            &mat3::identity(),
            &[0.0; 3],
            &params,
            None,
            search.config.closure_icp_target_resolution_m,
            search.config.kd_tree_leaf_points,
        );
        let structure = search
            .config
            .fit_structure_diagnostics
            .then(|| {
                let moved = crate::pointcloud::transform_cloud(
                    &source_cloud,
                    &icp.rotation,
                    &icp.translation,
                );
                crate::closure_check::connection_fit::fit_structure(
                    &moved,
                    &target_cloud,
                    &tree,
                    &params,
                    search.config.fit_structure_correlogram_sample,
                    search.config.fit_structure_ladder_steps,
                )
            })
            .flatten();
        let (rotation, translation) =
            search.measured_onto(source - 1, &icp.rotation, &icp.translation);
        let target = (
            search.key_poses.rotation(source - 1),
            search.key_poses.position(source - 1),
        );
        let information = crate::closure_check::alignment_memo::closure_information(
            &icp.information?,
            (&target.0, &target.1),
            (&rotation, &translation),
        );
        let floor = crate::closure_check::connection_fit::quantization_floor(
            grid,
            search.config.submap_resolution,
            search.mean_reach,
        );
        Some(NeighbourFit {
            source,
            rotation,
            translation,
            covariance: closure_noise(&information, &floor)?.covariance,
            converged: icp.converged,
            source_points: source_cloud.len(),
            target_points: target_cloud.len(),
            structure,
        })
    }
}
