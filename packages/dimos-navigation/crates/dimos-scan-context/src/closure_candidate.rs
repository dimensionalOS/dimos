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
    /// Optional trailing field; NaN = unset.
    pub inlier_probability: f64,
    /// Optional trailing field after it: the map the match is in; empty = the live run, else a prior map's name.
    pub match_map: String,
}

/// Reads big-endian fields off the front of a buffer.
struct Reader<'a>(&'a [u8]);

impl Reader<'_> {
    fn take(&mut self, byte_count: usize) -> io::Result<&[u8]> {
        if self.0.len() < byte_count {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "ClosureCandidate too short",
            ));
        }
        let (head, rest) = self.0.split_at(byte_count);
        self.0 = rest;
        Ok(head)
    }
    fn f64(&mut self) -> io::Result<f64> {
        Ok(f64::from_be_bytes(
            self.take(size_of::<f64>())?.try_into().expect("8 bytes"),
        ))
    }
    fn i32(&mut self) -> io::Result<i32> {
        Ok(i32::from_be_bytes(
            self.take(size_of::<i32>())?.try_into().expect("4 bytes"),
        ))
    }
    fn text(&mut self) -> io::Result<String> {
        let length =
            u32::from_be_bytes(self.take(size_of::<u32>())?.try_into().expect("4 bytes")) as usize;
        String::from_utf8(self.take(length)?.to_vec())
            .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error))
    }
}

impl ClosureCandidate {
    /// ts, source, query_time, match_time, guess (xyz, xyzw), covariance, score, look_alikes, distinctiveness, rank, proposed, guess_yaw, walked[, inlier_probability[, match_map]].
    pub fn decode(bytes: &[u8]) -> io::Result<Self> {
        let mut reader = Reader(bytes);
        let ts = reader.f64()?;
        let source = reader.text()?;
        let (query_time, match_time) = (reader.f64()?, reader.f64()?);
        let mut pose = [0.0; 7];
        for value in pose.iter_mut() {
            *value = reader.f64()?;
        }
        let mut guess_covariance = [0.0; 36];
        for value in guess_covariance.iter_mut() {
            *value = reader.f64()?;
        }
        let score = reader.f64()?;
        let look_alikes = reader.i32()?;
        let distinctiveness = reader.f64()?;
        let rank = reader.i32()?;
        let proposed = reader.take(1)?[0] != 0;
        let guess_yaw = reader.f64()?;
        let walked = reader.i32()?;
        let inlier_probability = if reader.0.is_empty() {
            f64::NAN
        } else {
            reader.f64()?
        };
        let match_map = if reader.0.is_empty() {
            String::new()
        } else {
            reader.text()?
        };
        Ok(Self {
            ts,
            source,
            query_time,
            match_time,
            guess_position: [pose[0], pose[1], pose[2]],
            guess_orientation_xyzw: [pose[3], pose[4], pose[5], pose[6]],
            guess_covariance,
            score,
            look_alikes,
            distinctiveness,
            rank,
            proposed,
            guess_yaw,
            walked,
            inlier_probability,
            match_map,
        })
    }
    /// The wire bytes `decode` reads (the trailing inlier_probability only when it or a match_map is set, the match_map only when set).
    pub fn encode(&self) -> Vec<u8> {
        let mut bytes = self.ts.to_be_bytes().to_vec();
        bytes.extend((self.source.len() as u32).to_be_bytes());
        bytes.extend(self.source.as_bytes());
        let pose = self
            .guess_position
            .iter()
            .chain(&self.guess_orientation_xyzw)
            .chain(&self.guess_covariance);
        for value in [self.query_time, self.match_time].iter().chain(pose) {
            bytes.extend(value.to_be_bytes());
        }
        bytes.extend(self.score.to_be_bytes());
        bytes.extend(self.look_alikes.to_be_bytes());
        bytes.extend(self.distinctiveness.to_be_bytes());
        bytes.extend(self.rank.to_be_bytes());
        bytes.push(self.proposed as u8);
        bytes.extend(self.guess_yaw.to_be_bytes());
        bytes.extend(self.walked.to_be_bytes());
        if !self.inlier_probability.is_nan() || !self.match_map.is_empty() {
            bytes.extend(self.inlier_probability.to_be_bytes());
        }
        if !self.match_map.is_empty() {
            bytes.extend((self.match_map.len() as u32).to_be_bytes());
            bytes.extend(self.match_map.as_bytes());
        }
        bytes
    }
}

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

/// `answer` as the candidates a source sends: each of `matches` (its walk `walked` deep) by rank, the proposal flagged, or one "no match" record.
pub fn candidates_of(
    answer: &QueryAnswer,
    matches: &[Match],
    walked: usize,
    keyframe_times: impl Fn(usize) -> f64,
    n_sectors: usize,
    source: &str,
    ts: f64,
) -> Vec<ClosureCandidate> {
    let query_time = keyframe_times(answer.query);
    candidates_at(
        answer,
        matches,
        walked,
        query_time,
        keyframe_times,
        n_sectors,
        source,
        ts,
    )
}

/// `candidates_of` with the query's time given and the matches' times from `match_times` (another map's numbering).
#[allow(clippy::too_many_arguments)]
fn candidates_at(
    answer: &QueryAnswer,
    matches: &[Match],
    walked: usize,
    query_time: f64,
    match_times: impl Fn(usize) -> f64,
    n_sectors: usize,
    source: &str,
    ts: f64,
) -> Vec<ClosureCandidate> {
    let proposal = answer.proposal;
    let walked_proposal = proposal.and_then(|proposed_match| {
        matches
            .iter()
            .find(|candidate_match| candidate_match.keyframe == proposed_match.keyframe)
    });
    // a proposal the walk didn't reach as a match is sent unwalked, ahead of the matches
    let unwalked = proposal.filter(|_| walked_proposal.is_none());
    let sent: Vec<(Match, bool)> = unwalked
        .iter()
        .map(|proposed_match| (*proposed_match, true))
        .chain(matches.iter().map(|candidate_match| {
            (
                *candidate_match,
                walked_proposal
                    .is_some_and(|walked_match| walked_match.keyframe == candidate_match.keyframe),
            )
        }))
        .collect();
    // a yaw-only guess: half a sector is the yaw it can be off by
    let half_sector = std::f64::consts::PI / n_sectors as f64;
    let mut yaw_covariance = [0.0; 36];
    yaw_covariance[2 * 6 + 2] = half_sector * half_sector;
    let base = ClosureCandidate {
        ts,
        source: source.to_string(),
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
            // the message's guess places query points in the match's frame: the negation of yaw_from_shift's yaw
            let guess_yaw = -found.yaw;
            let half_yaw = guess_yaw / 2.0;
            ClosureCandidate {
                match_time: match_times(found.keyframe),
                guess_orientation_xyzw: [0.0, 0.0, half_yaw.sin(), half_yaw.cos()],
                guess_covariance: yaw_covariance,
                score: score_of_distance(found.distance),
                rank: found.rank.map_or(-1, |rank| rank as i32),
                proposed,
                guess_yaw,
                ..base.clone()
            }
        })
        .collect()
}

/// A query's premap answer (`query_premap_walk`) as cross-map candidates, as `candidates_of`; none without a proposal.
#[allow(clippy::too_many_arguments)]
pub fn premap_candidates(
    answer: &QueryAnswer,
    matches: &[Match],
    walked: usize,
    query_time: f64,
    premap_times: impl Fn(usize) -> f64,
    premap: &str,
    n_sectors: usize,
    source: &str,
    ts: f64,
) -> Vec<ClosureCandidate> {
    if answer.proposal.is_none() {
        return Vec::new();
    }
    // the query is a live keyframe: its time is given, never looked up in the premap's numbering
    candidates_at(
        answer,
        matches,
        walked,
        query_time,
        premap_times,
        n_sectors,
        source,
        ts,
    )
    .into_iter()
    .map(|candidate| ClosureCandidate {
        match_map: premap.to_string(),
        ..candidate
    })
    .collect()
}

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

/// Every candidate of a candidate file, in order.
pub fn read_candidates(bytes: &[u8]) -> io::Result<Vec<ClosureCandidate>> {
    let mut candidates = Vec::new();
    let mut reader = Reader(bytes);
    while !reader.0.is_empty() {
        let length = u32::from_le_bytes(reader.take(size_of::<u32>())?.try_into().expect("4 bytes"))
            as usize;
        candidates.push(ClosureCandidate::decode(reader.take(length)?)?);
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
            guess_covariance: std::array::from_fn(|index| index as f64),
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

    /// Encode then decode gives the same candidate, bit for bit (a -0.0 yaw included), with or without the optional tail.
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

    /// A cross-map candidate carries its map name after a NaN inlier probability; one without decodes as the live run.
    #[test]
    fn match_map_round_trips_after_the_inlier_probability() {
        let mut cross = sample();
        cross.match_map = "v1".into();
        let bytes = cross.encode();
        assert_eq!(bytes.len(), sample().encode().len() + 8 + 4 + 2);
        let decoded = ClosureCandidate::decode(&bytes).expect("decodes");
        assert_eq!(decoded.match_map, "v1");
        assert!(decoded.inlier_probability.is_nan());
        assert_eq!(
            ClosureCandidate::decode(&sample().encode())
                .expect("decodes")
                .match_map,
            ""
        );
    }

    /// The bytes ClosureCandidate.lcm_encode packs decode here (field order and widths agree with the Python codec).
    #[test]
    fn decodes_the_python_layout() {
        let mut bytes = 12.5f64.to_be_bytes().to_vec();
        bytes.extend(2u32.to_be_bytes());
        bytes.extend(b"sc");
        for value in (0..45).map(|index| index as f64) {
            bytes.extend(value.to_be_bytes());
        }
        bytes.extend(0.5f64.to_be_bytes());
        bytes.extend(4i32.to_be_bytes());
        bytes.extend(0.125f64.to_be_bytes());
        bytes.extend((-1i32).to_be_bytes());
        bytes.push(1);
        bytes.extend(0.25f64.to_be_bytes());
        bytes.extend((-1i32).to_be_bytes());
        let decoded = ClosureCandidate::decode(&bytes).expect("decodes");
        assert_eq!((decoded.query_time, decoded.match_time), (0.0, 1.0));
        assert_eq!(decoded.guess_position, [2.0, 3.0, 4.0]);
        assert_eq!(decoded.guess_orientation_xyzw, [5.0, 6.0, 7.0, 8.0]);
        assert_eq!(decoded.guess_covariance[35], 44.0);
        assert_eq!(
            (decoded.score, decoded.look_alikes, decoded.rank),
            (0.5, 4, -1)
        );
        assert!(decoded.proposed && decoded.guess_yaw == 0.25 && decoded.walked == -1);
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
            .map(|point_index| {
                let angle = point_index as f32 * 0.05;
                let range = 3.0 + (point_index % 7) as f32;
                [
                    range * angle.cos(),
                    range * angle.sin(),
                    (point_index % 5) as f32 * 0.3,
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
        let matches = answer.walk.matches(1);
        let sent = super::premap_candidates(
            &answer,
            &matches,
            1,
            42.0,
            |keyframe| premap.time(keyframe),
            premap.name(),
            config.n_sectors,
            "scan_context",
            0.0,
        );
        assert!(!sent.is_empty());
        assert!(sent.iter().all(|candidate| candidate.query_time == 42.0
            && candidate.match_time == 7.0
            && candidate.match_map == "v1"));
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
