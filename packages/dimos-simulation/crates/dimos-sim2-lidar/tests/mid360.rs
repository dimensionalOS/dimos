// Copyright 2026-2027 Dimensional Inc.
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

//! The native Mid-360 pattern against Mid360Pattern's own directions (fixture from tests/fixtures/make_mid360.py), and its sweeps' timing.

use std::path::PathBuf;

use dimos_sim2_lidar::pattern::{Mid360Scan, ScanPattern};
use serde::Deserialize;

#[derive(Deserialize)]
struct Case {
    mid360_point_rate: f64,
    mid360_channels: i64,
    mid360_freq_fast: f64,
    mid360_freq_slow: f64,
    mid360_fast_orders: Vec<i64>,
    mid360_slow_orders: Vec<i64>,
    mid360_coefs_re: Vec<f64>,
    mid360_coefs_im: Vec<f64>,
    firings: Vec<i64>,
    directions: Vec<[f64; 3]>,
}

fn scan(keep_every: i64) -> (Mid360Scan, Case) {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/mid360_pattern.json");
    let case: Case = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let harmonics = case
        .mid360_fast_orders
        .iter()
        .copied()
        .zip(case.mid360_slow_orders.iter().copied())
        .collect();
    let scan = Mid360Scan {
        point_rate: case.mid360_point_rate,
        channels: case.mid360_channels,
        freq_fast: case.mid360_freq_fast,
        freq_slow: case.mid360_freq_slow,
        harmonics,
        coefs_re: case.mid360_coefs_re.clone(),
        coefs_im: case.mid360_coefs_im.clone(),
        keep_every,
    }
    .validated()
    .unwrap();
    (scan, case)
}

#[test]
fn directions_match_the_fitted_pattern() {
    let (scan, case) = scan(1);
    for (&firing, expected) in case.firings.iter().zip(&case.directions) {
        let got = scan.direction(firing);
        for axis in 0..3 {
            assert!(
                (got[axis] - expected[axis]).abs() < 1e-9,
                "firing {firing}: {got:?} != {expected:?}"
            );
        }
    }
}

#[test]
fn decimation_keeps_four_channels_and_absolute_firing_times() {
    let (scan, _) = scan(10);
    let rays = scan.rays(0, 100_000_000);
    assert_eq!(rays.directions.len(), 2000);
    assert_eq!(rays.lines[..8], [0, 1, 2, 3, 0, 1, 2, 3]);
    assert_eq!(
        rays.offsets_ns[..8],
        [0, 5000, 10000, 15000, 200000, 205000, 210000, 215000]
    );
}

#[test]
fn sweeps_of_any_length_tile_every_firing_once() {
    let (scan, case) = scan(1);
    let firing_period_ns = (1e9 / case.mid360_point_rate).round() as i64;
    let channels = case.mid360_channels;
    // 15 Hz: 66,666,667 ns sweeps, which split firing groups and start between firings.
    let duration = (1e9_f64 / 15.0).round() as i64;
    let mut every = Vec::new();
    for sweep in 0..6 {
        let start = sweep * duration;
        let rays = scan.rays(start, duration);
        for (&offset, &line) in rays.offsets_ns.iter().zip(&rays.lines) {
            assert!((0..duration).contains(&offset));
            assert_eq!(line as i64, (start + offset) / firing_period_ns % channels);
            every.push(start + offset);
        }
    }
    let expected: Vec<i64> = (0..every.len() as i64)
        .map(|i| i * firing_period_ns)
        .collect();
    assert_eq!(every, expected);
}
