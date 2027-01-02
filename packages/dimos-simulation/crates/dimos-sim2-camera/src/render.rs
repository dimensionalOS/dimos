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

//! Scene load and single-frame render, shared by the live module (`main.rs`) and the parity test against its reference frame.

use std::collections::{BTreeSet, HashMap};

use dimos_module::lcm_msgs::world_msgs::WorldState;
use usdcam::glam::{Mat3, Mat4 as GlamMat4, Quat, Vec3};
use usdcam::render::{Format, Renderer};
use usdcam::{Agx, Lens, Look, Style};

use crate::pose::{body_pose, eye_and_optical_axes, Mat4, Mount};

/// Everything usdcam needs to load one camera's scene: its USD, every moving body and this camera's own housing to hide.
pub struct CameraSetup {
    pub usd: String,
    /// Each moving body's prim path in `usd` (without the leading '/'), in the order their poses come.
    pub body_prims: Vec<String>,
    pub hidden: Vec<usize>,
    /// usdcam's cache cap, GB; 0 keeps usdcam's own default.
    pub cache_max_gb: f64,
}

/// Loads `setup`'s scene and opens a [`Renderer`] for one camera at `lens`'s intrinsics, handing back frames as `format`.
pub fn load(setup: &CameraSetup, lens: &Lens, format: Format) -> Result<Renderer, String> {
    let hidden: BTreeSet<usize> = setup.hidden.iter().copied().collect();
    let moving: BTreeSet<usize> = (0..setup.body_prims.len()).collect();
    // usdcam's own prim paths are absolute (a leading '/'); `setup.body_prims` are without it.
    let body_of = |path: &str| {
        let path = path.strip_prefix('/').unwrap_or(path);
        setup
            .body_prims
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
        &setup.body_prims.join("\n"),
        look.textures,
        look.sun_strength,
        &style,
    )
    .map_err(|e| format!("usdcam scene load: {e}"))?;
    let agx = Agx::builtin();
    let mut options = look.options(&scene, lens.pinhole, &style);
    options.format = format;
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
                .map(|row| body_pose([row[0], row[1], row[2]], [row[3], row[4], row[5], row[6]]))
        })
        .collect()
}

/// Each moving body's transform, as usdcam takes them, from `poses`.
fn body_transforms(poses: &[Mat4]) -> HashMap<usize, GlamMat4> {
    poses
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
        .collect()
}

/// `mount`'s camera view among `poses`, as usdcam takes it; `None` if `mount` names a body `poses` does not have.
fn view_of(mount: &Mount, poses: &[Mat4]) -> Option<(Vec3, Mat3)> {
    let view = crate::pose::view_pose(mount, poses)?;
    let (eye, axes) = eye_and_optical_axes(&view);
    let optical = Mat3::from_cols(
        Vec3::from(axes[0]),
        Vec3::from(axes[1]),
        Vec3::from(axes[2]),
    );
    Some((Vec3::from(eye), optical))
}

/// One frame of `renderer`'s scene, `mount`'s camera seeing `poses` (every moving body posed as given), waited for and written into `image`; `false` if `mount` names a body `poses` does not have.
pub fn render_rgb(
    renderer: &mut Renderer,
    mount: &Mount,
    poses: &[Mat4],
    image: &mut Vec<u8>,
) -> Result<bool, String> {
    if render_streaming(renderer, mount, poses, image)?.is_none() {
        return Ok(false);
    }
    renderer
        .flush_into(image)
        .map_err(|e| format!("usdcam flush: {e}"))?;
    Ok(true)
}

/// Start `mount`'s frame of `poses` and write into `image` the frame started on an earlier call, so the GPU draws one frame while the caller encodes the last: `Some(true)` when a frame was handed back, `Some(false)` on a call that handed none back yet, `None` if `mount` names a body `poses` does not have.
pub fn render_streaming(
    renderer: &mut Renderer,
    mount: &Mount,
    poses: &[Mat4],
    image: &mut Vec<u8>,
) -> Result<Option<bool>, String> {
    let Some(view) = view_of(mount, poses) else {
        return Ok(None);
    };
    Renderer::render_all_into(
        &mut [renderer],
        &[view],
        &body_transforms(poses),
        std::slice::from_mut(image),
    )
    .map(Some)
    .map_err(|e| format!("usdcam draw: {e}"))
}

fn row_major_to_mat3(pose: &Mat4) -> Mat3 {
    Mat3::from_cols(
        Vec3::new(pose[0][0] as f32, pose[1][0] as f32, pose[2][0] as f32),
        Vec3::new(pose[0][1] as f32, pose[1][1] as f32, pose[2][1] as f32),
        Vec3::new(pose[0][2] as f32, pose[1][2] as f32, pose[2][2] as f32),
    )
}
