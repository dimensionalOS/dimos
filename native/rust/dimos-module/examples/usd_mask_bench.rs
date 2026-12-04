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

//! Microseconds per cloud around the M20 at its default joint pose, in both modes. Run: `cargo run --release --features usd --example usd_mask_bench -- <points> <rounds> <warmup_rounds> <padding_m> <near_m> <far_m>` (e.g. `20000 500 50 0.02 1 10`)

#[path = "../tests/common/fixtures.rs"]
mod fixtures;

use std::hint::black_box;
use std::sync::LazyLock;
use std::time::Instant;

use dimos_module::usd::mask::{
    cloud_labels, mask_cloud, Body, Mode, Options, PointCloud, Transform,
};

static M20: LazyLock<String> = LazyLock::new(|| fixture("usd/m20.usda"));

fn fixture(path: &str) -> String {
    std::fs::read_to_string(fixtures::fixtures().join(path)).expect("the fixture reads")
}

/// What to time, from the command line: points per cloud, timed and untimed rounds, the body's padding, and how far the near and far halves of the cloud reach (m).
struct Args {
    points: usize,
    rounds: usize,
    warmup_rounds: usize,
    padding_m: f64,
    near_m: f32,
    far_m: f32,
}

const USAGE: &str =
    "usage: usd_mask_bench <points> <rounds> <warmup_rounds> <padding_m> <near_m> <far_m>";

fn args() -> Result<Args, String> {
    let given: Vec<String> = std::env::args().skip(1).collect();
    let [points, rounds, warmup_rounds, padding_m, near_m, far_m] = given.as_slice() else {
        return Err(USAGE.to_string());
    };
    fn number<T: std::str::FromStr>(name: &str, text: &str) -> Result<T, String> {
        text.parse()
            .map_err(|_| format!("{name} must be a number, not {text:?}"))
    }
    Ok(Args {
        points: number("points", points)?,
        rounds: number("rounds", rounds)?,
        warmup_rounds: number("warmup_rounds", warmup_rounds)?,
        padding_m: number("padding_m", padding_m)?,
        near_m: number("near_m", near_m)?,
        far_m: number("far_m", far_m)?,
    })
}

/// `count` points evenly spread through the cube reaching `reach` from the body on every axis.
fn lattice(count: usize, reach: f32) -> impl Iterator<Item = [f32; 3]> {
    let side = (count as f64).cbrt().ceil().max(1.0) as usize;
    let at = move |step: usize| -reach + 2.0 * reach * (step as f32 + 0.5) / side as f32;
    (0..count).map(move |i| [at(i % side), at(i / side % side), at(i / (side * side))])
}

fn time(what: &str, args: &Args, mut run: impl FnMut() -> usize) {
    // Untimed first, to warm caches and the allocator.
    for _ in 0..args.warmup_rounds {
        black_box(run());
    }
    let mut per_cloud: Vec<f64> = (0..args.rounds)
        .map(|_| {
            let start = Instant::now();
            black_box(run());
            start.elapsed().as_secs_f64() * 1e6
        })
        .collect();
    per_cloud.sort_by(f64::total_cmp);
    let at = |q: f64| {
        per_cloud
            .get(((per_cloud.len() - 1) as f64 * q) as usize)
            .copied()
            .unwrap_or(f64::NAN)
    };
    println!(
        "{what:<34} median {:>7.1} us   p10 {:>7.1}   p90 {:>7.1}",
        at(0.5),
        at(0.1),
        at(0.9)
    );
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = args()?;
    let body = Body::from_usd(
        M20.as_str(),
        &Options {
            padding_m: args.padding_m,
            links: None,
        },
    )?;
    // Half the points near the body (many on it), half far out like a lidar sweep.
    let near = args.points / 2;
    let points: Vec<[f32; 3]> = lattice(near, args.near_m)
        .chain(lattice(args.points - near, args.far_m))
        .collect();
    let cloud = PointCloud::from_xyz(&points);
    let posed = body.pose(|_| Some(0.0), &Transform::IDENTITY)?;
    let on_body = cloud_labels(&posed, &cloud)?
        .iter()
        .filter(|l| **l != 0)
        .count();
    println!(
        "{} shapes on {} links, {} points, {on_body} on the body",
        body.shape_count(),
        body.label_names().len(),
        args.points
    );
    time("pose (per cloud)", &args, || {
        body.pose(|_| Some(0.0), &Transform::IDENTITY)
            .map_or(0, |p| p.label_names().len())
    });
    time("mask_cloud Filter", &args, || {
        mask_cloud(&posed, &cloud, Mode::Filter).map_or(0, |c| c.data.len())
    });
    time("mask_cloud Label", &args, || {
        mask_cloud(&posed, &cloud, Mode::Label).map_or(0, |c| c.data.len())
    });
    time("cloud_labels", &args, || {
        cloud_labels(&posed, &cloud).map_or(0, |l| l.len())
    });
    Ok(())
}
