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

//! The keyframe index: every keyframe's descriptor and ring key, and the newest keyframe's query against the older ones.

use rayon::prelude::*;

use std::sync::Arc;

use crate::descriptor::{self, Descriptor, PreparedDescriptor, RingKey, MAX_COSINE_DISTANCE};

/// What the index needs besides the descriptor grid; a field left out of a JSON config takes the module's default.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(
    feature = "native",
    derive(serde::Serialize, serde::Deserialize),
    serde(default)
)]
pub struct Config {
    pub n_rings: usize,
    pub n_sectors: usize,
    /// Ignore points beyond this planar range; <= 0 = set once from the first cloud (`scan_reach_share`).
    pub max_range_m: f64,
    /// Ring-key neighbours a proposal is scored from.
    pub candidate_top_k: usize,
    /// Accepted cosine distance (0..2).
    pub match_threshold: f64,
    /// Added to body-frame z so ground cells are positive.
    pub lidar_height_m: f64,
    /// The share of a cloud's points an automatic max range keeps.
    pub scan_reach_share: f64,
    /// The newest this many keyframes before a query are never its matches (GSC: a target's submap must leave out the query's scan).
    pub recent_keyframes_skipped: usize,
}

/// The module's defaults (`module.py`): Kim & Kim 2018's grid and threshold, the range set from the first cloud.
impl Default for Config {
    fn default() -> Config {
        let published = descriptor::Config::default();
        Config {
            n_rings: published.n_rings,
            n_sectors: published.n_sectors,
            max_range_m: 0.0,
            candidate_top_k: published.candidate_top_k,
            match_threshold: published.match_threshold,
            lidar_height_m: published.lidar_height_m,
            scan_reach_share: 0.95,
            recent_keyframes_skipped: 6,
        }
    }
}

impl Config {
    fn descriptor(&self) -> descriptor::Config {
        descriptor::Config {
            n_rings: self.n_rings,
            n_sectors: self.n_sectors,
            max_range_m: self.max_range_m,
            candidate_top_k: self.candidate_top_k,
            match_threshold: self.match_threshold,
            lidar_height_m: self.lidar_height_m,
        }
    }
}

/// How deep a look-alike count walks at `pressure`: top_k / (1 - pressure) ranks are needed to meet top_k that are not the query's place.
pub fn look_alike_cap(top_k: usize, pressure: f64) -> usize {
    (top_k as f64 / (1.0 - pressure))
        .ceil()
        .min(usize::MAX as f64) as usize
}

/// An older keyframe the query matched: its walk rank (None: proposed but outside the look-alike threshold), distance and yaw.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Match {
    pub keyframe: usize,
    pub rank: Option<usize>,
    pub distance: f32,
    /// `yaw_from_shift` of its best column shift (-0.0 at shift 0).
    pub yaw: f64,
}

/// The newest keyframe's answer: its distinctiveness, the proposal, and the look-alike walk to score as deep as asked.
#[derive(Debug, Clone)]
pub struct QueryAnswer {
    pub query: usize,
    /// Occupied cells over all cells; None without a descriptor (no cloud).
    pub distinctiveness: Option<f64>,
    /// The closest of the ring key's top k under the threshold (as f32).
    pub proposal: Option<Match>,
    /// Best and second cosine distance over the top k (2 = none).
    pub best_distance: f32,
    pub second_distance: f32,
    /// Keyframes the ring key ranked.
    pub ranked: usize,
    /// The older keyframes in walk order, scored only as deep as a look-alike count asks (`LookAlikeWalk::matches`).
    pub walk: Arc<LookAlikeWalk>,
}

/// One query's look-alike walk: the ring-key ranking, ordered and scored on the full descriptor only as deep as asked.
#[derive(Debug)]
pub struct LookAlikeWalk {
    query: Arc<PreparedDescriptor>,
    /// The ranking after the proposal's top-k ordering, and the descriptors it indexes (as the query saw them).
    ranking: Vec<(f32, usize)>,
    descriptors: Vec<Arc<PreparedDescriptor>>,
    match_threshold: f64,
    n_sectors: usize,
}

impl LookAlikeWalk {
    /// Keyframes the walk can reach.
    pub fn len(&self) -> usize {
        self.ranking.len()
    }
    pub fn is_empty(&self) -> bool {
        self.ranking.is_empty()
    }
    /// The matches among the first `depth` walked (each the first places a look-alike count reaches), by rank.
    pub fn matches(&self, depth: usize) -> Vec<Match> {
        let depth = depth.min(self.ranking.len());
        let mut ranking = self.ranking.clone();
        // the walk's batches (1, 1, 2, 4, ...) until the first `depth` are in order; the rest is never read
        let mut ordered = 0;
        while ordered < depth {
            let batch = ordered.max(1);
            descriptor::order_closest(&mut ranking, ordered, batch);
            ordered += batch;
        }
        let threshold = self.match_threshold;
        ranking[..depth]
            .par_iter()
            .enumerate()
            .filter_map(|(rank, &(_, idx))| {
                let (distance, shift) = self.query.best_distance(&self.descriptors[idx]);
                ((distance as f64) < threshold).then(|| Match {
                    keyframe: idx,
                    rank: Some(rank),
                    distance,
                    yaw: descriptor::yaw_from_shift(shift, self.n_sectors),
                })
            })
            .collect()
    }
}

/// Every keyframe's descriptor and ring key, in arrival order.
pub struct ScanContextIndex {
    config: Config,
    descriptors: Vec<Arc<PreparedDescriptor>>,
    ring_keys: Vec<RingKey>,
}

impl ScanContextIndex {
    pub fn new(config: Config) -> ScanContextIndex {
        ScanContextIndex {
            config,
            descriptors: Vec::new(),
            ring_keys: Vec::new(),
        }
    }
    pub fn config(&self) -> &Config {
        &self.config
    }
    pub fn len(&self) -> usize {
        self.descriptors.len()
    }
    pub fn is_empty(&self) -> bool {
        self.descriptors.is_empty()
    }
    /// Add the next keyframe's body-frame cloud (None: no cloud); a non-positive max range is set once from the first cloud.
    pub fn add_keyframe(&mut self, cloud: Option<&[[f32; 3]]>) {
        if let Some(cloud) = cloud {
            if self.config.max_range_m <= 0.0 {
                let auto_range = descriptor::auto_max_range(cloud, self.config.scan_reach_share);
                if auto_range > 0.0 {
                    self.config.max_range_m = auto_range;
                    eprintln!(
                        "scan-context: auto ring range = {auto_range:.2} m (from cloud extent)"
                    );
                }
            }
        }
        let descriptor = match cloud {
            Some(cloud) if self.config.max_range_m > 0.0 => {
                descriptor::make_descriptor(cloud, &self.config.descriptor())
            }
            _ => Descriptor::empty(),
        };
        // an empty descriptor's ring key is empty too
        self.ring_keys.push(descriptor::make_ring_key(&descriptor));
        self.descriptors
            .push(Arc::new(PreparedDescriptor::new(descriptor)));
    }
    /// The newest keyframe against every older one but the `recent_keyframes_skipped`; None while none is old enough.
    pub fn query_newest(&self) -> Option<QueryAnswer> {
        self.query_at(self.descriptors.len().checked_sub(1)?)
    }
    /// Keyframe `query` as `query_newest` answered it when it was the newest (queries are independent of later keyframes).
    pub fn query_at(&self, query: usize) -> Option<QueryAnswer> {
        let older = query.saturating_sub(self.config.recent_keyframes_skipped);
        if older == 0 {
            return None;
        }
        let descriptor = &self.descriptors[query];
        let mut answer = QueryAnswer {
            query,
            distinctiveness: None,
            proposal: None,
            best_distance: MAX_COSINE_DISTANCE,
            second_distance: MAX_COSINE_DISTANCE,
            ranked: 0,
            walk: Arc::new(LookAlikeWalk {
                query: descriptor.clone(),
                ranking: Vec::new(),
                descriptors: Vec::new(),
                match_threshold: self.config.match_threshold,
                n_sectors: self.config.n_sectors,
            }),
        };
        if descriptor.is_empty() {
            return Some(answer);
        }
        answer.distinctiveness = Some(
            descriptor::descriptor_occupancy(&descriptor.descriptor) as f64
                / descriptor.descriptor.data.len() as f64,
        );
        let mut ranked =
            descriptor::ring_key_distances(&self.ring_keys[query], &self.ring_keys[..older]);
        answer.ranked = ranked.len();
        let top_k = self.config.candidate_top_k;
        descriptor::order_closest(&mut ranked, 0, top_k);
        // the proposal: ring-key rank, then the full descriptor of the closest k
        let mut best_dist_filtered = self.config.match_threshold as f32;
        for &(_, idx) in ranked.iter().take(top_k) {
            let (distance, shift) = descriptor.best_distance(&self.descriptors[idx]);
            if distance < answer.best_distance {
                answer.second_distance = answer.best_distance; // demote previous best
                answer.best_distance = distance;
            } else if distance < answer.second_distance {
                answer.second_distance = distance;
            }
            if distance < best_dist_filtered {
                best_dist_filtered = distance;
                answer.proposal = Some(Match {
                    keyframe: idx,
                    rank: None,
                    distance,
                    yaw: descriptor::yaw_from_shift(shift, self.config.n_sectors),
                });
            }
        }
        answer.walk = Arc::new(LookAlikeWalk {
            query: descriptor.clone(),
            ranking: ranked,
            descriptors: self.descriptors[..older].to_vec(),
            match_threshold: self.config.match_threshold,
            n_sectors: self.config.n_sectors,
        });
        Some(answer)
    }
}

impl ScanContextIndex {
    /// Keyframe `query`'s occupied cells over all cells (NaN without a descriptor), as `query_at` reports it.
    pub fn distinctiveness(&self, query: usize) -> f64 {
        match self.descriptors.get(query) {
            Some(descriptor) if !descriptor.is_empty() => {
                descriptor::descriptor_occupancy(&descriptor.descriptor) as f64
                    / descriptor.descriptor.data.len() as f64
            }
            _ => f64::NAN,
        }
    }
    /// Keyframe `query`'s best match in a prior map (`PremapIndex`): its ring key's top k there, the closest under the threshold.
    pub fn query_premap(&self, query: usize, premap: &PremapIndex) -> Option<Match> {
        self.query_premap_walk(query, premap)?.proposal
    }
    /// Keyframe `query` against every premap keyframe, answered as `query_at` answers a live one.
    pub fn query_premap_walk(&self, query: usize, premap: &PremapIndex) -> Option<QueryAnswer> {
        let descriptor = self.descriptors.get(query)?;
        if descriptor.is_empty() {
            return None;
        }
        let proposal = premap.best_match(descriptor, &self.ring_keys[query]);
        let mut ranked = descriptor::ring_key_distances(&self.ring_keys[query], &premap.ring_keys);
        let top_k = premap.config.candidate_top_k;
        descriptor::order_closest(&mut ranked, 0, top_k);
        Some(QueryAnswer {
            query,
            distinctiveness: Some(self.distinctiveness(query)),
            proposal,
            best_distance: proposal.map_or(MAX_COSINE_DISTANCE, |proposed_match| {
                proposed_match.distance
            }),
            second_distance: MAX_COSINE_DISTANCE,
            ranked: ranked.len(),
            walk: Arc::new(LookAlikeWalk {
                query: descriptor.clone(),
                ranking: ranked,
                descriptors: premap.descriptors.clone(),
                match_threshold: premap.config.match_threshold,
                n_sectors: premap.config.n_sectors,
            }),
        })
    }
}

/// A prior map's keyframes, apart from the live ones (their own numbering and times): a live query's best match there is a cross-map candidate.
pub struct PremapIndex {
    name: String,
    config: Config,
    descriptors: Vec<Arc<PreparedDescriptor>>,
    ring_keys: Vec<RingKey>,
    times: Vec<f64>,
}

impl PremapIndex {
    /// An empty index for map `name`, describing keyframes with `config` (the live index's, so descriptors compare).
    pub fn new(name: &str, config: Config) -> PremapIndex {
        PremapIndex {
            name: name.to_string(),
            config,
            descriptors: Vec::new(),
            ring_keys: Vec::new(),
            times: Vec::new(),
        }
    }
    /// Map `name`'s keyframes (time, body cloud) at `config`, ring range from keyframe `recent_keyframes_skipped - 1` (else config's).
    pub fn from_keyframes(
        name: &str,
        mut config: Config,
        keyframes: &[(f64, Option<&[[f32; 3]]>)],
    ) -> PremapIndex {
        let first = config
            .recent_keyframes_skipped
            .saturating_sub(1)
            .min(keyframes.len().saturating_sub(1));
        // the first cloud from that keyframe on with a planar reach (a missing or flat one sets none)
        if let Some(range) = keyframes[first..]
            .iter()
            .filter_map(|&(_, cloud)| cloud)
            .map(|cloud| descriptor::auto_max_range(cloud, config.scan_reach_share))
            .find(|&range| range > 0.0)
        {
            config.max_range_m = range;
        }
        let mut premap = PremapIndex::new(name, config);
        for &(time, cloud) in keyframes {
            premap.add_keyframe(time, cloud);
        }
        premap
    }
    pub fn name(&self) -> &str {
        &self.name
    }
    /// The config its keyframes were described with: the live index must share its ring range for descriptors to compare.
    pub fn config(&self) -> &Config {
        &self.config
    }
    pub fn len(&self) -> usize {
        self.descriptors.len()
    }
    pub fn is_empty(&self) -> bool {
        self.descriptors.is_empty()
    }
    /// The premap keyframe `keyframe`'s data time (in the premap's recording).
    pub fn time(&self, keyframe: usize) -> f64 {
        self.times[keyframe]
    }
    /// Add the premap's next keyframe: its data time and body-frame cloud, described at the config's ring range (none set: no descriptor).
    pub fn add_keyframe(&mut self, time: f64, cloud: Option<&[[f32; 3]]>) {
        let descriptor = match cloud {
            Some(cloud) if self.config.max_range_m > 0.0 => {
                descriptor::make_descriptor(cloud, &self.config.descriptor())
            }
            _ => Descriptor::empty(),
        };
        self.ring_keys.push(descriptor::make_ring_key(&descriptor));
        self.descriptors
            .push(Arc::new(PreparedDescriptor::new(descriptor)));
        self.times.push(time);
    }
    /// The closest of `ring_key`'s top k premap keyframes under the match threshold, as `query_at` picks a proposal.
    fn best_match(&self, descriptor: &PreparedDescriptor, ring_key: &RingKey) -> Option<Match> {
        let mut ranked = descriptor::ring_key_distances(ring_key, &self.ring_keys);
        let top_k = self.config.candidate_top_k;
        descriptor::order_closest(&mut ranked, 0, top_k);
        let mut best: Option<Match> = None;
        let mut best_distance = self.config.match_threshold as f32;
        for &(_, idx) in ranked.iter().take(top_k) {
            let (distance, shift) = descriptor.best_distance(&self.descriptors[idx]);
            if distance < best_distance {
                best_distance = distance;
                best = Some(Match {
                    keyframe: idx,
                    rank: None,
                    distance,
                    yaw: descriptor::yaw_from_shift(shift, self.config.n_sectors),
                });
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::{Config, ScanContextIndex};

    fn config() -> Config {
        Config {
            n_rings: 20,
            n_sectors: 60,
            max_range_m: 0.0,
            candidate_top_k: 10,
            match_threshold: 0.4,
            lidar_height_m: 2.0,
            scan_reach_share: 0.95,
            recent_keyframes_skipped: 2,
        }
    }

    /// A box room scan seen from `offset` metres along x.
    fn room(offset: f32) -> Vec<[f32; 3]> {
        (0..400)
            .map(|point_index| {
                let angle = point_index as f32 / 400.0 * std::f32::consts::TAU;
                let (point_x, point_y) = (6.0 * angle.cos() - offset, 4.0 * angle.sin());
                [point_x, point_y, 0.3 + (point_index % 7) as f32 * 0.2]
            })
            .collect()
    }

    /// No query until a keyframe is older than the skipped window; a revisit is proposed and is also its own first match.
    #[test]
    fn a_revisit_is_proposed_once_old_enough() {
        let mut index = ScanContextIndex::new(config());
        index.add_keyframe(Some(&room(0.0)));
        assert!(index.query_newest().is_none());
        for offset in [3.0, 6.0] {
            index.add_keyframe(Some(&room(offset)));
        }
        index.add_keyframe(Some(&room(0.0)));
        let answer = index.query_newest().expect("keyframe 0 is old enough");
        let proposal = answer.proposal.expect("the revisit matches");
        assert_eq!(proposal.keyframe, 0);
        let matches = answer.walk.matches(usize::MAX);
        assert_eq!((matches[0].keyframe, matches[0].rank), (0, Some(0)));
        // a shallower walk reads the same first ranks
        assert_eq!(answer.walk.matches(1), matches[..1].to_vec());
        assert!(answer
            .distinctiveness
            .is_some_and(|distinctiveness| distinctiveness > 0.0 && distinctiveness <= 1.0));
        // a keyframe without a cloud is answered with nothing to match
        index.add_keyframe(None);
        let empty = index.query_newest().expect("old enough");
        assert!(empty.distinctiveness.is_none() && empty.walk.is_empty());
    }

    /// A live keyframe matches the prior map's keyframe of the same place, even with no live keyframe old enough to query.
    #[test]
    fn a_live_keyframe_matches_its_place_in_a_prior_map() {
        let mut config = config();
        config.max_range_m = 8.0;
        let mut premap = super::PremapIndex::new("v1", config);
        for (time, offset) in [(10.0, 6.0), (11.0, 0.0), (12.0, 3.0)] {
            premap.add_keyframe(time, Some(&room(offset)));
        }
        let mut index = ScanContextIndex::new(config);
        index.add_keyframe(Some(&room(0.0)));
        let found = index.query_premap(0, &premap).expect("same room");
        assert_eq!((found.keyframe, premap.time(found.keyframe)), (1, 11.0));
        assert_eq!(premap.name(), "v1");
    }
}
