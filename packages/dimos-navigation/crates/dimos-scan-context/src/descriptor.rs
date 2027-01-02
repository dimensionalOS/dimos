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

//! The Scan Context descriptor (Kim & Kim 2018): polar max-z grid, ring key, column-shift cosine distance.

use std::cmp::Ordering;
use std::f64::consts::PI;

/// The largest cosine distance (opposite descriptors): the "nothing matched yet" start of a minimum.
pub const MAX_COSINE_DISTANCE: f32 = 2.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Config {
    pub n_rings: usize,
    pub n_sectors: usize,
    /// Ignore points beyond this planar range.
    pub max_range_m: f64,
    /// Ring-key neighbours to score with the full descriptor.
    pub candidate_top_k: usize,
    /// Accepted cosine distance (0..2).
    pub match_threshold: f64,
    /// Added to body-frame z so ground cells are positive (negative cells break cosine distance).
    pub lidar_height_m: f64,
}

/// Standalone defaults (tests): Kim & Kim 2018's published parameters; the index builds its own from `index::Config`.
impl Default for Config {
    fn default() -> Config {
        Config {
            n_rings: 20,
            n_sectors: 60,
            max_range_m: 80.0,
            candidate_top_k: 10,
            match_threshold: 0.4,
            lidar_height_m: 2.0,
        }
    }
}

/// (n_rings x n_sectors) max-z matrix, row-major. Empty cells are 0.
#[derive(Debug, Clone, PartialEq)]
pub struct Descriptor {
    pub n_rings: usize,
    pub n_sectors: usize,
    pub data: Vec<f32>,
}

impl Descriptor {
    pub fn zeros(n_rings: usize, n_sectors: usize) -> Descriptor {
        Descriptor {
            n_rings,
            n_sectors,
            data: vec![0.0; n_rings * n_sectors],
        }
    }

    /// A 0x0 descriptor, for a keyframe without a cloud.
    pub fn empty() -> Descriptor {
        Descriptor {
            n_rings: 0,
            n_sectors: 0,
            data: Vec::new(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    #[inline]
    pub fn at(&self, ring: usize, sector: usize) -> f32 {
        self.data[ring * self.n_sectors + sector]
    }

    #[inline]
    fn at_mut(&mut self, ring: usize, sector: usize) -> &mut f32 {
        &mut self.data[ring * self.n_sectors + sector]
    }
}

/// Mean per row, the coarse retrieval feature.
pub type RingKey = Vec<f32>;

/// The polar max-z descriptor of a body-frame scan; points beyond `max_range_m` or at the origin are ignored.
pub fn make_descriptor(points: &[[f32; 3]], config: &Config) -> Descriptor {
    let mut descriptor = Descriptor::zeros(config.n_rings, config.n_sectors);
    if config.n_rings == 0 || config.n_sectors == 0 || config.max_range_m <= 0.0 {
        return descriptor;
    }

    let ring_step = config.max_range_m / config.n_rings as f64;
    let sector_step = 2.0 * PI / config.n_sectors as f64;
    let height_offset = config.lidar_height_m as f32;

    for point in points {
        let point_x = point[0] as f64;
        let point_y = point[1] as f64;
        let point_z = point[2];

        let range = (point_x * point_x + point_y * point_y).sqrt();
        // a point at the sensor has no azimuth (a no-return)
        if range >= config.max_range_m || range <= 0.0 {
            continue;
        }

        let ring = (range / ring_step).floor() as i64;
        if ring < 0 || ring >= config.n_rings as i64 {
            continue;
        }

        let mut azimuth = point_y.atan2(point_x);
        if azimuth < 0.0 {
            azimuth += 2.0 * PI;
        }
        let mut sector = (azimuth / sector_step).floor() as i64;
        if sector < 0 {
            sector = 0;
        }
        if sector >= config.n_sectors as i64 {
            sector = config.n_sectors as i64 - 1;
        }

        let shifted_z = point_z + height_offset;
        // clipped to >= 0 so 0 stays "no point"
        let cell_value = if shifted_z > 0.0 { shifted_z } else { 0.0 };
        let cell = descriptor.at_mut(ring as usize, sector as usize);
        if cell_value > *cell {
            *cell = cell_value;
        }
    }
    descriptor
}

/// The planar range within which `share` of a scan's points lie (0.0 if empty); resolved once, as descriptors need equal binning.
pub fn auto_max_range(points: &[[f32; 3]], share: f64) -> f64 {
    let mut ranges: Vec<f64> = points
        .iter()
        .map(|point| ((point[0] as f64).powi(2) + (point[1] as f64).powi(2)).sqrt())
        .filter(|range| *range > 0.0)
        .collect();
    if ranges.is_empty() {
        return 0.0;
    }
    let index = ((ranges.len() - 1) as f64 * share).round() as usize;
    *ranges.select_nth_unstable_by(index, f64::total_cmp).1
}

/// Mean per row, over all columns including empty ones.
pub fn make_ring_key(descriptor: &Descriptor) -> RingKey {
    let mut key = vec![0.0f32; descriptor.n_rings];
    if descriptor.n_sectors == 0 {
        return key;
    }
    for (ring, slot) in key.iter_mut().enumerate() {
        let mut sum = 0.0f32;
        for sector in 0..descriptor.n_sectors {
            sum += descriptor.at(ring, sector);
        }
        *slot = sum / descriptor.n_sectors as f32;
    }
    key
}

/// Mean column cosine distance with `candidate` shifted `shift` columns: 0 = identical, 2 = opposite or no shared columns.
pub fn column_cosine_distance(query: &Descriptor, candidate: &Descriptor, shift: i32) -> f32 {
    if query.n_rings != candidate.n_rings || query.n_sectors != candidate.n_sectors {
        return 2.0;
    }
    let cols = query.n_sectors as i32;
    if cols == 0 {
        return 2.0;
    }

    let mut total = 0.0f32;
    let mut valid_cols = 0usize;
    for sector in 0..cols {
        let shifted_sector = (((sector + shift) % cols + cols) % cols) as usize;
        let column = sector as usize;
        let mut dot = 0.0f32;
        let mut query_sq = 0.0f32;
        let mut candidate_sq = 0.0f32;
        for row in 0..query.n_rings {
            let query_bin = query.at(row, column);
            let candidate_bin = candidate.at(row, shifted_sector);
            dot += query_bin * candidate_bin;
            query_sq += query_bin * query_bin;
            candidate_sq += candidate_bin * candidate_bin;
        }
        let query_norm = query_sq.sqrt();
        let candidate_norm = candidate_sq.sqrt();
        // an empty column (on either side) has no direction
        if (query_norm * candidate_norm).partial_cmp(&0.0) != Some(Ordering::Greater) {
            continue;
        }
        let cos_sim = dot / (query_norm * candidate_norm);
        total += 1.0 - cos_sim;
        valid_cols += 1;
    }
    if valid_cols == 0 {
        return 2.0;
    }
    total / valid_cols as f32
}

/// (min distance, its shift) over all column shifts; `yaw_from_shift` turns the shift into yaw.
pub fn best_distance(query: &Descriptor, candidate: &Descriptor) -> (f32, i32) {
    let cols = query.n_sectors as i32;
    let mut min_distance = MAX_COSINE_DISTANCE;
    let mut best_shift = 0i32;
    for shift in 0..cols {
        let distance = column_cosine_distance(query, candidate, shift);
        if distance < min_distance {
            min_distance = distance;
            best_shift = shift;
        }
    }
    (min_distance, best_shift)
}

/// Columns a matching step works on at once (one register-width chunk of per-column dot products).
const LANES: usize = 32;

/// A descriptor ready for fast matching: its column norms, its rows padded to whole chunks, and its rows twice over so every column shift is a plain slice.
#[derive(Debug, Clone, PartialEq)]
pub struct PreparedDescriptor {
    pub descriptor: Descriptor,
    column_norms: Vec<f32>,
    /// The column norms twice over (column (j + shift) at `shift + j`).
    doubled_norms: Vec<f32>,
    /// Rows padded with zeros to `stride` columns.
    padded_rows: Vec<f32>,
    /// Each row twice, then zeros to `doubled_stride`: column (j + shift) of row i at `i * doubled_stride + shift + j`.
    doubled_rows: Vec<f32>,
    stride: usize,
    doubled_stride: usize,
}

impl PreparedDescriptor {
    pub fn new(descriptor: Descriptor) -> PreparedDescriptor {
        let (rings, sectors) = (descriptor.n_rings, descriptor.n_sectors);
        // each column's norm, summed over rings in order (as `column_cosine_distance` sums it)
        let column_norms: Vec<f32> = (0..sectors)
            .map(|sector| {
                let mut sq = 0.0f32;
                for row in 0..rings {
                    let value = descriptor.at(row, sector);
                    sq += value * value;
                }
                sq.sqrt()
            })
            .collect();
        let stride = sectors.div_ceil(LANES) * LANES;
        let doubled_stride = sectors + stride;
        let mut padded_rows = vec![0.0f32; rings * stride];
        let mut doubled_rows = vec![0.0f32; rings * doubled_stride];
        for row_index in 0..rings {
            let row = &descriptor.data[row_index * sectors..(row_index + 1) * sectors];
            padded_rows[row_index * stride..row_index * stride + sectors].copy_from_slice(row);
            let doubled = &mut doubled_rows[row_index * doubled_stride..];
            doubled[..sectors].copy_from_slice(row);
            doubled[sectors..2 * sectors].copy_from_slice(row);
        }
        let doubled_norms = column_norms.iter().chain(&column_norms).copied().collect();
        PreparedDescriptor {
            descriptor,
            column_norms,
            doubled_norms,
            padded_rows,
            doubled_rows,
            stride,
            doubled_stride,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.descriptor.is_empty()
    }

    /// `best_distance` bit for bit: every float operation in the same order, the per-column dots computed a chunk of columns at a time.
    pub fn best_distance(&self, candidate: &PreparedDescriptor) -> (f32, i32) {
        let (query, other) = (&self.descriptor, &candidate.descriptor);
        let (rings, cols) = (query.n_rings, query.n_sectors);
        let mut min_distance = MAX_COSINE_DISTANCE;
        let mut best_shift = 0i32;
        if rings != other.n_rings || cols != other.n_sectors || cols == 0 {
            return (min_distance, best_shift);
        }
        let mut dots = vec![0.0f32; self.stride];
        for shift in 0..cols {
            // each column's dot over the rings in order, `LANES` columns at once (padding lanes are never read)
            for (chunk, chunk_dots) in dots.as_chunks_mut::<LANES>().0.iter_mut().enumerate() {
                let mut sums = [0.0f32; LANES];
                let column_offset = chunk * LANES;
                for row_index in 0..rings {
                    let row: &[f32; LANES] = self.padded_rows
                        [row_index * self.stride + column_offset..][..LANES]
                        .try_into()
                        .expect("a chunk");
                    let shifted: &[f32; LANES] = candidate.doubled_rows
                        [row_index * candidate.doubled_stride + shift + column_offset..][..LANES]
                        .try_into()
                        .expect("a chunk");
                    for lane in 0..LANES {
                        sums[lane] += row[lane] * shifted[lane];
                    }
                }
                *chunk_dots = sums;
            }
            let mut total = 0.0f32;
            let mut valid_cols = 0usize;
            let shifted_norms = &candidate.doubled_norms[shift..shift + cols];
            for ((dot, norm), shifted_norm) in dots[..cols]
                .iter()
                .zip(&self.column_norms)
                .zip(shifted_norms)
            {
                let norms = norm * shifted_norm;
                // an empty column (on either side) has no direction
                if norms.partial_cmp(&0.0) != Some(Ordering::Greater) {
                    continue;
                }
                total += 1.0 - dot / norms;
                valid_cols += 1;
            }
            let distance = if valid_cols == 0 {
                2.0
            } else {
                total / valid_cols as f32
            };
            if distance < min_distance {
                min_distance = distance;
                best_shift = shift as i32;
            }
        }
        (min_distance, best_shift)
    }
}

/// Count of occupied (non-zero) cells: how much of the polar FOV returned structure out to range.
pub fn descriptor_occupancy(descriptor: &Descriptor) -> usize {
    descriptor.data.iter().filter(|&&value| value > 0.0).count()
}

/// Sector shift (0..n_sectors) -> yaw in radians, wrapped into [-pi, pi].
pub fn yaw_from_shift(shift: i32, n_sectors: usize) -> f64 {
    let mut yaw = -2.0 * PI * shift as f64 / n_sectors as f64;
    if yaw < -PI {
        yaw += 2.0 * PI;
    }
    yaw
}

/// `(ring-key L2 distance, index)` to every candidate, unordered; skips keys of a different length (cloud-less keyframes).
pub fn ring_key_distances(query_key: &RingKey, candidates: &[RingKey]) -> Vec<(f32, usize)> {
    let mut distances: Vec<(f32, usize)> = Vec::with_capacity(candidates.len());
    for (idx, key) in candidates.iter().enumerate() {
        if key.len() != query_key.len() || key.is_empty() {
            continue;
        }
        let mut sq = 0.0f32;
        for (candidate_value, query_value) in key.iter().zip(query_key.iter()) {
            let difference = candidate_value - query_value;
            sq += difference * difference;
        }
        distances.push((sq.sqrt(), idx));
    }
    distances
}

/// Make `ranking[from..from + count]` the closest `count` of `ranking[from..]`, ascending; the rest stays unordered.
pub fn order_closest(ranking: &mut [(f32, usize)], from: usize, count: usize) {
    let start = from.min(ranking.len());
    let rest = &mut ranking[start..];
    let count = count.min(rest.len());
    if count == 0 {
        return;
    }
    let by_distance = |left: &(f32, usize), right: &(f32, usize)| left.0.total_cmp(&right.0);
    if count < rest.len() {
        rest.select_nth_unstable_by(count - 1, by_distance);
    }
    rest[..count].sort_unstable_by(by_distance);
}

/// Order all of `ranking` as the look-alike walk does: batches as large as everything ordered so far (1, 1, 2, 4, ...), each the closest of the rest.
pub fn order_as_walked(ranking: &mut [(f32, usize)]) {
    let mut ordered = 0;
    while ordered < ranking.len() {
        let batch = ordered.max(1);
        order_closest(ranking, ordered, batch);
        ordered += batch;
    }
}
