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

//! Scene load and single-frame render, shared by the live module (`main.rs`) and the parity test against the Python renderer.

use std::collections::{BTreeSet, HashMap};

use dimos_module::lcm_msgs::world_msgs::WorldState;
use usdcam::glam::{Mat3, Mat4 as GlamMat4, Quat, Vec3};
use usdcam::render::Renderer;
use usdcam::{Agx, Lens, Look, Style};

use crate::pose::{eye_and_optical_axes, homogeneous, quaternion_to_matrix, Mat4, Mount};

/// Everything usdcam needs to load one camera's scene: its USD, every moving body and this camera's own housing to hide.
pub struct CameraSetup {
    pub usd: String,
    pub bodies: Vec<String>,
    pub hidden: Vec<usize>,
    /// usdcam's cache cap, GB; 0 keeps usdcam's own default.
    pub cache_max_gb: f64,
}

/// Loads `setup`'s scene and opens a [`Renderer`] for one camera at `lens`'s intrinsics.
pub fn load(setup: &CameraSetup, lens: &Lens) -> Result<Renderer, String> {
    let hidden: BTreeSet<usize> = setup.hidden.iter().copied().collect();
    let moving: BTreeSet<usize> = (0..setup.bodies.len()).collect();
    // usdcam's own prim paths are absolute (a leading '/'); `setup.bodies` is named as MuJoCo and WorldState name them (without it).
    let body_of = |path: &str| {
        let path = path.strip_prefix('/').unwrap_or(path);
        setup
            .bodies
            .iter()
            .position(|known| known == path)
            .map(|index| (index, true))
    };
    if setup.cache_max_gb > 0.0 {
        std::env::set_var("USDCAM_CACHE_MAX_GB", setup.cache_max_gb.to_string());
    }
    let look = Look::default();
    let style = Style::default();
    let scene = usdcam::cache::load(
        &setup.usd,
        &body_of,
        &setup.bodies.join("\n"),
        look.textures,
        look.sun_strength,
        &style,
    )
    .map_err(|e| format!("usdcam scene load: {e}"))?;
    let agx = Agx::builtin();
    let options = look.options(&scene, lens.pinhole, &style);
    Renderer::new(&scene, &moving, &hidden, &agx, options)
        .map_err(|e| format!("usdcam renderer: {e}"))
}

/// Every moving body's world pose from `state`, in `bodies`' order; `None` if `state` does not yet name one of them.
pub fn body_poses(state: &WorldState, bodies: &[String]) -> Option<Vec<Mat4>> {
    bodies
        .iter()
        .map(|path| {
            dimos_sim2_world::body_pose(state, path)
                .ok()
                .flatten()
                .map(|row| {
                    homogeneous(
                        quaternion_to_matrix([row[3], row[4], row[5], row[6]]),
                        [row[0], row[1], row[2]],
                    )
                })
        })
        .collect()
}

/// One frame of `renderer`'s scene, `mount`'s camera seeing `poses` (every moving body posed as given), as raw interleaved RGB24; `false` if `mount` names a body `poses` does not have.
pub fn render_rgb(
    renderer: &mut Renderer,
    mount: &Mount,
    poses: &[Mat4],
    image: &mut Vec<u8>,
) -> Result<bool, String> {
    let Some(view) = crate::pose::view_pose(mount, poses) else {
        return Ok(false);
    };
    let (eye, axes) = eye_and_optical_axes(&view);
    let optical = Mat3::from_cols(
        Vec3::from(axes[0]),
        Vec3::from(axes[1]),
        Vec3::from(axes[2]),
    );
    let body_transforms: HashMap<usize, GlamMat4> = poses
        .iter()
        .enumerate()
        .map(|(index, pose)| {
            let rotation = Quat::from_mat3(&row_major_to_mat3(pose));
            let position = Vec3::new(pose[0][3] as f32, pose[1][3] as f32, pose[2][3] as f32);
            (
                index,
                GlamMat4::from_rotation_translation(rotation, position),
            )
        })
        .collect();
    Renderer::render_all_into(
        &mut [renderer],
        &[(Vec3::from(eye), optical)],
        &body_transforms,
        std::slice::from_mut(image),
    )
    .map_err(|e| format!("usdcam draw: {e}"))?;
    renderer
        .flush_into(image)
        .map_err(|e| format!("usdcam flush: {e}"))?;
    Ok(true)
}

fn row_major_to_mat3(pose: &Mat4) -> Mat3 {
    Mat3::from_cols(
        Vec3::new(pose[0][0] as f32, pose[1][0] as f32, pose[2][0] as f32),
        Vec3::new(pose[0][1] as f32, pose[1][1] as f32, pose[2][1] as f32),
        Vec3::new(pose[0][2] as f32, pose[1][2] as f32, pose[2][2] as f32),
    )
}
