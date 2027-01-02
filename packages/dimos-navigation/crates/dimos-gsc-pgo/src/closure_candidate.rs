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

//! `gsc_msgs.ClosureCandidate` (packages/dimos-core/msgs/gsc_msgs/ClosureCandidate.lcm) as this crate uses it; the scan_context module sends it.

use std::io;

#[cfg(feature = "native")]
use dimos_module::lcm_msgs::gsc_msgs::ClosureCandidate as Wire;

/// One place a place-recognition source matched to a query keyframe; keyframes are named by their data time.
#[derive(Clone, Debug, PartialEq)]
pub struct ClosureCandidate {
    pub ts: f64,
    pub source: String,
    pub query_time: f64,
    /// NaN: the source searched the query and found nothing.
    pub match_time: f64,
    /// The query keyframe's pose in the match keyframe's frame (xyz, quaternion xyzw); identity = no guess.
    pub guess_position: [f64; 3],
    pub guess_orientation_xyzw: [f64; 4],
    /// 6x6 (rot, pos) row-major; 0 = unknown.
    pub guess_covariance: [f64; 36],
    /// 0..1, higher is a better match.
    pub score: f64,
    /// How many other candidates the source sends for this query.
    pub look_alikes: i32,
    /// 0..1, how much the query can tell places apart (NaN = unknown).
    pub distinctiveness: f64,
    /// Position in the source's look-alike walk for this query; -1 = not walked.
    pub rank: i32,
    /// The source proposes this match as a loop closure (else it only counts as a look-alike place).
    pub proposed: bool,
    /// The guess's yaw (rad) exactly, as a quaternion cannot carry it bit for bit; NaN = none.
    pub guess_yaw: f64,
    /// How deep the source's look-alike walk went for this query: matches ranked past it were not looked for (-1 = all).
    pub walked: i32,
    /// Prior chance the match is real; NaN = unset.
    pub inlier_probability: f64,
    /// The map the match is in; empty = the live run, else a prior map's name.
    pub match_map: String,
}

#[cfg(feature = "native")]
impl ClosureCandidate {
    /// From `gsc_msgs.ClosureCandidate`'s LCM bytes.
    pub fn decode(bytes: &[u8]) -> io::Result<Self> {
        let m = Wire::decode(bytes)?;
        let (p, q) = (&m.guess.position, &m.guess.orientation);
        Ok(Self {
            ts: m.header.stamp.sec as f64 + m.header.stamp.nsec as f64 * 1e-9,
            source: m.source,
            query_time: m.query_time,
            match_time: m.match_time,
            guess_position: [p.x, p.y, p.z],
            guess_orientation_xyzw: [q.x, q.y, q.z, q.w],
            guess_covariance: m.guess_covariance,
            score: m.score,
            look_alikes: m.look_alikes,
            distinctiveness: m.distinctiveness,
            rank: m.rank,
            proposed: m.proposed,
            guess_yaw: m.guess_yaw,
            walked: m.walked,
            inlier_probability: if m.has_inlier_probability {
                m.inlier_probability
            } else {
                f64::NAN
            },
            match_map: m.match_map,
        })
    }
}

/// The cosine distance a score came from (exact for every distance `score_of_distance` maps without rounding).
pub fn distance_of_score(score: f64) -> f32 {
    ((1.0 - score) * 2.0) as f32
}

/// Every candidate of a candidate file (each one's bytes after their length, u32 little-endian), in order.
#[cfg(feature = "native")]
pub fn read_candidates(mut bytes: &[u8]) -> io::Result<Vec<ClosureCandidate>> {
    let mut candidates = Vec::new();
    while !bytes.is_empty() {
        let too_short = || io::Error::new(io::ErrorKind::UnexpectedEof, "candidate file cut short");
        let (length, rest) = bytes.split_first_chunk::<4>().ok_or_else(too_short)?;
        let length = u32::from_le_bytes(*length) as usize;
        let (candidate, rest) = rest.split_at_checked(length).ok_or_else(too_short)?;
        candidates.push(ClosureCandidate::decode(candidate)?);
        bytes = rest;
    }
    Ok(candidates)
}
