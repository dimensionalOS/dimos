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

//! Microseconds per cloud around the M20 at its default joint pose, in both modes. Run: `cargo run --release --features usd --example usd_mask_bench -- <points> <rounds> <padding_m>` (e.g. `20000 500 0.02`)

use std::hint::black_box;
use std::time::Instant;

use dimos_module::usd::mask::{
    cloud_labels, mask_cloud, Body, Mode, Options, PointCloud, Transform,
};

const M20: &str = include_str!("../tests/fixtures/usd/m20.usda");

/// What to time, from the command line: points per cloud, timed rounds, and the body's padding in meters.
struct Args {
    points: usize,
    rounds: usize,
    padding_m: f64,
}

fn args() -> Result<Args, String> {
    let given: Vec<String> = std::env::args().skip(1).collect();
    let [points, rounds, padding_m] = given.as_slice() else {
        return Err("usage: usd_mask_bench <points> <rounds> <padding_m>".to_string());
    };
    let number = |name: &str, text: &str| format!("{name} must be a number, not {text:?}");
    Ok(Args {
        points: points.parse().map_err(|_| number("points", points))?,
        rounds: rounds.parse().map_err(|_| number("rounds", rounds))?,
        padding_m: padding_m
            .parse()
            .map_err(|_| number("padding_m", padding_m))?,
    })
}

/// xorshift64*, in [-1, 1)
fn uniform(state: &mut u64) -> f32 {
    *state ^= *state >> 12;
    *state ^= *state << 25;
    *state ^= *state >> 27;
    let bits = state.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40;
    bits as f32 / (1u64 << 23) as f32 - 1.0
}

fn time(what: &str, rounds: usize, mut run: impl FnMut() -> usize) {
    // A tenth of the rounds again, untimed, to warm caches and the allocator first.
    for _ in 0..rounds / 10 {
        black_box(run());
    }
    let mut per_cloud: Vec<f64> = (0..rounds)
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
    let Args {
        points: point_count,
        rounds,
        padding_m,
    } = args()?;
    let body = Body::from_usd(
        M20,
        &Options {
            padding_m,
            links: None,
        },
    )?;
    let mut seed = 0x9E37_79B9_7F4A_7C15;
    // half the points within 1 m of the body (many on it), half out to 10 m like a lidar sweep
    let points: Vec<[f32; 3]> = (0..point_count)
        .map(|i| {
            let reach = if i % 2 == 0 { 1.0 } else { 10.0 };
            [
                uniform(&mut seed) * reach,
                uniform(&mut seed) * reach,
                uniform(&mut seed) * reach * 0.5,
            ]
        })
        .collect();
    let cloud = PointCloud::from_xyz(&points);
    let posed = body.pose(|_| Some(0.0), &Transform::IDENTITY)?;
    let on_body = cloud_labels(&posed, &cloud)?
        .iter()
        .filter(|l| **l != 0)
        .count();
    println!(
        "{} shapes on {} links, {point_count} points, {on_body} on the body",
        body.shape_count(),
        body.label_names().len()
    );
    time("pose (per cloud)", rounds, || {
        body.pose(|_| Some(0.0), &Transform::IDENTITY)
            .map_or(0, |p| p.label_names().len())
    });
    time("mask_cloud Filter", rounds, || {
        mask_cloud(&posed, &cloud, Mode::Filter).map_or(0, |c| c.data.len())
    });
    time("mask_cloud Label", rounds, || {
        mask_cloud(&posed, &cloud, Mode::Label).map_or(0, |c| c.data.len())
    });
    time("cloud_labels", rounds, || {
        cloud_labels(&posed, &cloud).map_or(0, |l| l.len())
    });
    Ok(())
}
