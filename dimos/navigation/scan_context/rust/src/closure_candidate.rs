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

//! The big-endian wire format of `gsc_msgs.ClosureCandidate` (see its Python docstring), and a query's answer as candidates.

use std::io;

#[cfg(feature = "native")]
use dimos_module::lcm_msgs::gsc_msgs::ClosureCandidate as Wire;

use crate::index::{Match, QueryAnswer};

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

    /// As `gsc_msgs.ClosureCandidate`'s LCM bytes.
    pub fn encode(&self) -> Vec<u8> {
        let mut m = Wire::default();
        let sec = self.ts.floor();
        m.header.stamp.sec = sec as i32;
        m.header.stamp.nsec = ((self.ts - sec) * 1e9).round().min(999_999_999.0) as i32;
        m.source = self.source.clone();
        m.query_time = self.query_time;
        m.match_time = self.match_time;
        [m.guess.position.x, m.guess.position.y, m.guess.position.z] = self.guess_position;
        let [x, y, z, w] = self.guess_orientation_xyzw;
        (
            m.guess.orientation.x,
            m.guess.orientation.y,
            m.guess.orientation.z,
            m.guess.orientation.w,
        ) = (x, y, z, w);
        m.guess_covariance = self.guess_covariance;
        m.score = self.score;
        m.look_alikes = self.look_alikes;
        m.distinctiveness = self.distinctiveness;
        m.rank = self.rank;
        m.proposed = self.proposed;
        m.guess_yaw = self.guess_yaw;
        m.walked = self.walked;
        m.has_inlier_probability = !self.inlier_probability.is_nan();
        m.inlier_probability = if m.has_inlier_probability {
            self.inlier_probability
        } else {
            0.0
        };
        m.match_map = self.match_map.clone();
        m.encode()
    }
}

/// The `source` this module's candidates carry.
pub const SOURCE: &str = "scan_context";

/// Cross-map candidates' `match_map`: GSC relocalizes against one premap, whatever it is named.
pub const PREMAP: &str = "premap";

/// The score a cosine distance (0..2) sends: 1 at identical, 0 at opposite.
pub fn score_of_distance(distance: f32) -> f64 {
    1.0 - distance as f64 / 2.0
}

/// The cosine distance a score came from (exact for every distance `score_of_distance` maps without rounding).
pub fn distance_of_score(score: f64) -> f32 {
    ((1.0 - score) * 2.0) as f32
}

/// `answer` as the candidates sent: each match of its walk `walked` deep by rank, the proposal flagged, or one "no match" record.
pub fn candidates_of(
    answer: &QueryAnswer,
    walked: usize,
    keyframe_times: impl Fn(usize) -> f64,
    n_sectors: usize,
    ts: f64,
) -> Vec<ClosureCandidate> {
    let query_time = keyframe_times(answer.query);
    candidates_at(answer, walked, query_time, keyframe_times, n_sectors, ts)
}

/// `candidates_of` with the query's time given and the matches' times from `match_times` (another map's numbering).
fn candidates_at(
    answer: &QueryAnswer,
    walked: usize,
    query_time: f64,
    match_times: impl Fn(usize) -> f64,
    n_sectors: usize,
    ts: f64,
) -> Vec<ClosureCandidate> {
    let matches = answer.walk.matches(walked);
    let proposal = answer.proposal;
    let walked_proposal = proposal.and_then(|p| matches.iter().find(|m| m.keyframe == p.keyframe));
    // a proposal the walk didn't reach as a match is sent unwalked, ahead of the matches
    let unwalked = proposal.filter(|_| walked_proposal.is_none());
    let sent: Vec<(Match, bool)> = unwalked
        .iter()
        .map(|p| (*p, true))
        .chain(matches.iter().map(|m| {
            (
                *m,
                walked_proposal.is_some_and(|p| p.keyframe == m.keyframe),
            )
        }))
        .collect();
    // a yaw-only guess: half a sector is the yaw it can be off by
    let half_sector = std::f64::consts::PI / n_sectors as f64;
    let mut yaw_covariance = [0.0; 36];
    yaw_covariance[2 * 6 + 2] = half_sector * half_sector;
    let base = ClosureCandidate {
        ts,
        source: SOURCE.to_string(),
        query_time,
        match_time: f64::NAN,
        guess_position: [0.0; 3],
        guess_orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
        guess_covariance: [0.0; 36],
        score: 0.0,
        look_alikes: sent.len().saturating_sub(1) as i32,
        distinctiveness: answer.distinctiveness.unwrap_or(f64::NAN),
        rank: -1,
        proposed: false,
        guess_yaw: f64::NAN,
        walked: if walked >= answer.ranked {
            -1
        } else {
            walked as i32
        },
        inlier_probability: f64::NAN,
        match_map: String::new(),
    };
    if sent.is_empty() {
        return vec![base];
    }
    sent.into_iter()
        .map(|(found, proposed)| {
            let half_yaw = found.yaw / 2.0;
            ClosureCandidate {
                match_time: match_times(found.keyframe),
                guess_orientation_xyzw: [0.0, 0.0, half_yaw.sin(), half_yaw.cos()],
                guess_covariance: yaw_covariance,
                score: score_of_distance(found.distance),
                rank: found.rank.map_or(-1, |rank| rank as i32),
                proposed,
                guess_yaw: found.yaw,
                ..base.clone()
            }
        })
        .collect()
}

/// A query's premap answer (`query_premap_walk`) as cross-map candidates, as `candidates_of`; none without a proposal.
pub fn premap_candidates(
    answer: &QueryAnswer,
    walked: usize,
    query_time: f64,
    premap_times: impl Fn(usize) -> f64,
    premap: &str,
    n_sectors: usize,
    ts: f64,
) -> Vec<ClosureCandidate> {
    if answer.proposal.is_none() {
        return Vec::new();
    }
    // the query is a live keyframe: its time is given, never looked up in the premap's numbering
    candidates_at(answer, walked, query_time, premap_times, n_sectors, ts)
        .into_iter()
        .map(|candidate| ClosureCandidate {
            match_map: premap.to_string(),
            ..candidate
        })
        .collect()
}

#[cfg(feature = "native")]
/// A candidate file (`scan-context-offline --output`): each candidate's wire bytes after their length (u32, little-endian).
pub fn write_candidates(
    out: &mut impl io::Write,
    candidates: &[ClosureCandidate],
) -> io::Result<()> {
    for candidate in candidates {
        let bytes = candidate.encode();
        out.write_all(&(bytes.len() as u32).to_le_bytes())?;
        out.write_all(&bytes)?;
    }
    Ok(())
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

#[cfg(test)]
mod tests {
    use super::{distance_of_score, score_of_distance, ClosureCandidate};

    fn sample() -> ClosureCandidate {
        ClosureCandidate {
            ts: 12.5,
            source: "scan_context".into(),
            query_time: 100.25,
            match_time: 50.125,
            guess_position: [0.0, 1.0, 2.0],
            guess_orientation_xyzw: [0.0, 0.0, 0.5, 0.75],
            guess_covariance: std::array::from_fn(|i| i as f64),
            score: 0.9,
            look_alikes: 3,
            distinctiveness: 0.25,
            rank: 2,
            proposed: true,
            guess_yaw: -0.0,
            walked: 40,
            inlier_probability: f64::NAN,
            match_map: String::new(),
        }
    }

    /// Encode then decode gives the same candidate, bit for bit (a -0.0 yaw included), with an inlier probability or without.
    #[test]
    fn round_trips() {
        let candidate = sample();
        let decoded = ClosureCandidate::decode(&candidate.encode()).expect("decodes");
        assert_eq!(decoded.guess_yaw.to_bits(), (-0.0f64).to_bits());
        assert!(decoded.inlier_probability.is_nan());
        let mut tail = candidate.clone();
        tail.inlier_probability = 0.95;
        assert_eq!(
            ClosureCandidate::decode(&tail.encode()).expect("decodes"),
            tail
        );
        let mut no_tail = decoded.clone();
        no_tail.inlier_probability = 0.0;
        let mut expected = candidate.clone();
        expected.inlier_probability = 0.0;
        assert_eq!(no_tail, expected);
        assert!(ClosureCandidate::decode(&candidate.encode()[..40]).is_err());
        // a candidate file holds them in order
        let mut file = Vec::new();
        super::write_candidates(&mut file, &[tail.clone(), expected.clone()]).unwrap();
        let read = super::read_candidates(&file).unwrap();
        assert_eq!((read[0].clone(), read[1].inlier_probability), (tail, 0.0));
    }

    /// A cross-map candidate keeps its map name (with no inlier probability); one without decodes as the live run.
    #[test]
    fn match_map_round_trips() {
        let mut cross = sample();
        cross.match_map = "v1".into();
        let decoded = ClosureCandidate::decode(&cross.encode()).expect("decodes");
        assert_eq!(decoded.match_map, "v1");
        assert!(decoded.inlier_probability.is_nan());
        assert_eq!(
            ClosureCandidate::decode(&sample().encode())
                .expect("decodes")
                .match_map,
            ""
        );
    }

    /// A live query numbered past the premap's last keyframe gets cross-map candidates (its time is never a premap lookup).
    #[test]
    fn a_live_query_past_the_premap_length_gets_its_candidates() {
        use crate::index::{Config, PremapIndex, ScanContextIndex};
        let config = Config {
            n_rings: 20,
            n_sectors: 60,
            max_range_m: 10.0,
            candidate_top_k: 10,
            match_threshold: 0.4,
            lidar_height_m: 2.0,
            scan_reach_share: 0.95,
            recent_keyframes_skipped: 0,
        };
        let room: Vec<[f32; 3]> = (0..400)
            .map(|i| {
                let angle = i as f32 * 0.05;
                let range = 3.0 + (i % 7) as f32;
                [
                    range * angle.cos(),
                    range * angle.sin(),
                    (i % 5) as f32 * 0.3,
                ]
            })
            .collect();
        let mut premap = PremapIndex::new("v1", config);
        premap.add_keyframe(7.0, Some(&room));
        let mut live = ScanContextIndex::new(config);
        for _ in 0..3 {
            live.add_keyframe(Some(&room));
        }
        let answer = live.query_premap_walk(2, &premap).expect("an answer");
        let sent = super::premap_candidates(
            &answer,
            1,
            42.0,
            |k| premap.time(k),
            premap.name(),
            config.n_sectors,
            0.0,
        );
        assert!(!sent.is_empty());
        assert!(sent
            .iter()
            .all(|c| c.query_time == 42.0 && c.match_time == 7.0 && c.match_map == "v1"));
    }

    /// Every cosine distance a descriptor gives (multiples of 2^-24 over a column count) comes back from its score.
    #[test]
    fn a_distance_survives_its_score() {
        for columns in 1..=60u32 {
            for steps in (0..=(1 << 25)).step_by(4099) {
                let distance = (steps as f32 * f32::EPSILON / 2.0) / columns as f32;
                assert_eq!(distance_of_score(score_of_distance(distance)), distance);
            }
        }
    }
}
