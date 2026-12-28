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

//! A local map the M20 sim captured at the foot of a 10 percent sidewalk ramp, where the
//! planner refused to move: one plane fit around the robot read the ramp 3 m on as a wall.
//! The map is its occupied voxels, one record per column (i - I0: u8, j - J0: u8, layers over K0: u32 mask), and each voxel's height in sixteenths of a voxel (4 bits, column then layer order).

use dimos_local_planner::module::ground::{self, Floor};
use dimos_local_planner::module::obstacles::VOXEL;
use dimos_local_planner::module::{emb, obstacles, planner};

const ROBOT: [f64; 3] = [-36.74, -17.61, 1.35];
const YAW: f64 = -1.49;
/// The voxel indices the records count from.
const I0: i64 = -509;
const J0: i64 = -263;
const K0: i64 = 8;

/// The captured map's returns, one per voxel at its recorded height to a sixteenth of a voxel.
fn voxels() -> Vec<[f32; 3]> {
    let heights = include_bytes!("data/m20_sim_ramp_heights.u8");
    let center = |k: i64| (k as f64 + 0.5) * VOXEL;
    let mut points = Vec::new();
    for r in include_bytes!("data/m20_sim_ramp_voxels.u8").chunks_exact(6) {
        let mask = u32::from_le_bytes([r[2], r[3], r[4], r[5]]);
        let (i, j) = (I0 + r[0] as i64, J0 + r[1] as i64);
        for b in (0..32).filter(|b| mask & (1 << b) != 0) {
            let n = points.len();
            let sixteenths = (heights[n / 2] >> (4 * (n % 2))) & 15;
            let z = ((K0 + b) as f64 + (sixteenths as f64 + 0.5) / 16.0) * VOXEL;
            points.push([center(i) as f32, center(j) as f32, z as f32]);
        }
    }
    points
}

/// The global route's arc to the carrot, in mm off the robot.
fn approach() -> Vec<[f64; 2]> {
    include_bytes!("data/m20_sim_ramp_approach.i16")
        .chunks_exact(4)
        .map(|c| {
            [0, 1].map(|i| i16::from_le_bytes([c[2 * i], c[2 * i + 1]]) as f64 / 1000.0 + ROBOT[i])
        })
        .collect()
}

#[test]
fn the_captured_ramp_is_planned_up_where_the_plane_alone_refused() {
    let config: planner::Config =
        serde_json::from_str(include_str!("data/m20_sim_ramp_config.json")).expect("config");
    let points = voxels();
    let approach = approach();
    let e = emb::dilated(config.embodiment.clone(), config.body_dilate_m);
    let model = obstacles::load(&config.obstacle_model, &e, config.step_cost).expect("model");
    let body = ROBOT[2] - config.embodiment.base_height;
    let g = ground::read(
        &points,
        ROBOT[0],
        ROBOT[1],
        body,
        &e,
        config.max_floor_grade,
    );
    let plan = |floor: &Floor| {
        planner::plan_once(
            &config,
            &e,
            model.as_ref(),
            &points,
            (ROBOT[0], ROBOT[1], YAW),
            &approach,
            None,
            floor,
            None,
        )
    };
    assert_eq!(
        plan(&g.plane.into()).poses.len(),
        1,
        "the plane alone planned up the ramp"
    );
    let up = plan(&g.floor);
    assert!(up.poses.len() > 1, "refused the ramp");
    // it climbs most of the way to the carrot, 7 m on and 0.3 m up
    let carrot = approach.last().expect("a carrot");
    let end = &up.poses.last().expect("a pose").pose.position;
    assert!(
        (end.x - carrot[0]).hypot(end.y - carrot[1]) < 1.0,
        "stopped at {end:?}"
    );
}
