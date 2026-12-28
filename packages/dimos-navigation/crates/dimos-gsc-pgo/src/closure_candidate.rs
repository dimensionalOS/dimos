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

//! `gsc_msgs.ClosureCandidate`'s big-endian wire format, read (see its Python docstring); the scan_context module writes it.

use std::io;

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
    fn take(&mut self, count: usize) -> io::Result<&[u8]> {
        if self.0.len() < count {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "ClosureCandidate too short",
            ));
        }
        let (head, rest) = self.0.split_at(count);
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
}

/// The cosine distance a score came from (exact for every distance `score_of_distance` maps without rounding).
pub fn distance_of_score(score: f64) -> f32 {
    ((1.0 - score) * 2.0) as f32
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
    use super::ClosureCandidate;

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
}
