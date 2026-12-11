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

//! pgo-eval's extra input files: `--landmark-sightings` and `--world-positions` CSVs.

use std::path::PathBuf;

/// A CSV file's non-blank, non-`#` lines, each with its numbers.
pub(crate) fn csv_rows(path: &PathBuf) -> Result<Vec<(String, Vec<f64>)>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    text.lines()
        .filter(|l| !l.trim().is_empty() && !l.starts_with('#'))
        .map(|line| {
            let v: Result<Vec<f64>, String> = line
                .split(',')
                .map(|x| x.trim().parse::<f64>().map_err(|e| format!("{line}: {e}")))
                .collect();
            Ok((line.to_string(), v?))
        })
        .collect()
}

/// A `--landmark-sightings` row: arrival time, sighting id, time, landmark, body-frame rotation, position, information, inlier probability.
pub(crate) type LandmarkSightingRow = (
    f64,
    Option<u64>,
    f64,
    u64,
    [[f64; 3]; 3],
    [f64; 3],
    [[f64; 6]; 6],
    f64,
);

/// The sightings of a `--landmark-sightings` file, in the order the module would get them.
pub(crate) fn read_landmark_sightings(path: &PathBuf) -> Result<Vec<LandmarkSightingRow>, String> {
    let mut sightings = Vec::new();
    for (line, row) in csv_rows(path)? {
        // an odd count ends in the inlier probability (else unset)
        let (row, inlier_probability) = match row.len() % 2 {
            1 => (&row[..row.len() - 1], row[row.len() - 1]),
            _ => (&row[..], f64::NAN),
        };
        // 16 / 46 values lead with the publish time and sighting id; 14 / 44 are sighted and published at once
        let (published, sighting, v) = match row.len() {
            16 | 46 => (row[0], Some(row[1] as u64), &row[2..]),
            _ => (row[0], None, row),
        };
        let position = [v[2], v[3], v[4]];
        let (rotation, information) = match v.len() {
            14 => {
                let point = dimos_gsc_pgo::solve::landmarks::LandmarkSighting::point(
                    0,
                    0,
                    position,
                    std::array::from_fn(|i| std::array::from_fn(|j| v[5 + 3 * i + j])),
                );
                (point.rotation, point.information)
            }
            44 => (
                rotation_vector([v[5], v[6], v[7]]),
                dimos_gsc_pgo::solve::landmarks::known_inverse(&std::array::from_fn(|i| {
                    std::array::from_fn(|j| v[8 + 6 * i + j])
                })),
            ),
            _ => {
                return Err(format!(
                    "{line}: needs 14 values (time, landmark id, xyz, 3x3 covariance) or 44 (time, landmark id, xyz, \
                     rotation vector, 6x6 covariance), either led by publish time and sighting id, optionally \
                     followed by the inlier probability"
                ))
            }
        };
        sightings.push((
            published,
            sighting,
            v[0],
            v[1] as u64,
            rotation,
            position,
            information,
            inlier_probability,
        ));
    }
    // stable: a sighting's republishes keep their file order
    sightings.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(sightings)
}

/// Below this angle (rad) the rotation is taken as identity, so the axis is never divided by ~0.
const IDENTITY_ANGLE: f64 = 1e-12;

/// One `--world-positions` row, its columns in file order.
#[repr(C)]
struct WorldPositionRow {
    time: f64,
    frame: f64,
    position: [f64; 3],
    covariance: [[f64; 3]; 3],
    lever: [f64; 3],
}

/// `--world-positions` columns: one per f64 of a row.
const WORLD_POSITION_COLUMNS: usize =
    std::mem::size_of::<WorldPositionRow>() / std::mem::size_of::<f64>();

/// Rotation by axis-angle `w` (Rodrigues).
pub(crate) fn rotation_vector(w: [f64; 3]) -> [[f64; 3]; 3] {
    let angle = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
    if angle < IDENTITY_ANGLE {
        return dimos_gsc_pgo::mat3::identity();
    }
    let axis = [w[0] / angle, w[1] / angle, w[2] / angle];
    let half = angle / 2.0;
    dimos_gsc_pgo::mat3::mat_from_quat(&[
        half.cos(),
        axis[0] * half.sin(),
        axis[1] * half.sin(),
        axis[2] * half.sin(),
    ])
}

/// A `--world-positions` fix: time, frame, sensor lever, position and covariance.
pub(crate) type WorldPositionFix = (f64, u32, [f64; 3], [f64; 3], [[f64; 3]; 3]);

/// The fixes of a `--world-positions` file, in time order.
pub(crate) fn read_world_positions(path: &PathBuf) -> Result<Vec<WorldPositionFix>, String> {
    let mut fixes = Vec::new();
    for (line, v) in csv_rows(path)? {
        if v.len() != WORLD_POSITION_COLUMNS {
            return Err(format!(
                "{line}: needs {WORLD_POSITION_COLUMNS} values (time, frame, xyz, 3x3 covariance, lever xyz)"
            ));
        }
        let mut column = v.iter().copied();
        let mut next = || column.next().unwrap_or(f64::NAN);
        let row = WorldPositionRow {
            time: next(),
            frame: next(),
            position: std::array::from_fn(|_| next()),
            covariance: std::array::from_fn(|_| std::array::from_fn(|_| next())),
            lever: std::array::from_fn(|_| next()),
        };
        fixes.push((
            row.time,
            row.frame as u32,
            row.lever,
            row.position,
            row.covariance,
        ));
    }
    fixes.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(fixes)
}
