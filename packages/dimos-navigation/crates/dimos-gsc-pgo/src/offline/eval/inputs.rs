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
    let text =
        std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))?;
    text.lines()
        .filter(|line| !line.trim().is_empty() && !line.starts_with('#'))
        .map(|line| {
            let numbers: Result<Vec<f64>, String> = line
                .split(',')
                .map(|field| {
                    field
                        .trim()
                        .parse::<f64>()
                        .map_err(|error| format!("{line}: {error}"))
                })
                .collect();
            Ok((line.to_string(), numbers?))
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
        let (published, sighting, values) = match row.len() {
            16 | 46 => (row[0], Some(row[1] as u64), &row[2..]),
            _ => (row[0], None, row),
        };
        let position = [values[2], values[3], values[4]];
        let (rotation, information) = match values.len() {
            14 => {
                let point = dimos_gsc_pgo::solve::landmarks::LandmarkSighting::point(
                    0,
                    0,
                    position,
                    std::array::from_fn(|row| {
                        std::array::from_fn(|column| values[5 + 3 * row + column])
                    }),
                );
                (point.rotation, point.information)
            }
            44 => (
                rotation_vector([values[5], values[6], values[7]]),
                dimos_gsc_pgo::solve::landmarks::known_inverse(&std::array::from_fn(|row| {
                    std::array::from_fn(|column| values[8 + 6 * row + column])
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
            values[0],
            values[1] as u64,
            rotation,
            position,
            information,
            inlier_probability,
        ));
    }
    // stable: a sighting's republishes keep their file order
    sightings.sort_by(|sighting_a, sighting_b| sighting_a.0.total_cmp(&sighting_b.0));
    Ok(sightings)
}

/// Below this angle (rad) the rotation is taken as identity, so the axis is never divided by ~0.
const IDENTITY_ANGLE: f64 = 1e-12;

/// `--world-positions` columns: time, frame, xyz, row-major 3x3 covariance, lever xyz.
const WORLD_POSITION_COLUMNS: usize = 17;

/// Rotation by axis-angle `axis_angle` (Rodrigues).
pub(crate) fn rotation_vector(axis_angle: [f64; 3]) -> [[f64; 3]; 3] {
    let angle = (axis_angle[0] * axis_angle[0]
        + axis_angle[1] * axis_angle[1]
        + axis_angle[2] * axis_angle[2])
        .sqrt();
    if angle < IDENTITY_ANGLE {
        return dimos_gsc_pgo::mat3::identity();
    }
    let axis = [
        axis_angle[0] / angle,
        axis_angle[1] / angle,
        axis_angle[2] / angle,
    ];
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
    for (line, values) in csv_rows(path)? {
        if values.len() != WORLD_POSITION_COLUMNS {
            return Err(format!(
                "{line}: needs {WORLD_POSITION_COLUMNS} values (time, frame, xyz, 3x3 covariance, lever xyz)"
            ));
        }
        fixes.push((
            values[0],
            values[1] as u32,
            [values[14], values[15], values[16]],
            [values[2], values[3], values[4]],
            [
                [values[5], values[6], values[7]],
                [values[8], values[9], values[10]],
                [values[11], values[12], values[13]],
            ],
        ));
    }
    fixes.sort_by(|fix_a, fix_b| fix_a.0.total_cmp(&fix_b.0));
    Ok(fixes)
}
