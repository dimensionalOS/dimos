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

//! Which frames to detect and where.
//!
//! Until a tag is seen, whole frames at the search rate. Once tags are seen, frames at the track
//! rate, each searched only in a window around the last frame's tags, with a whole frame still at
//! the search rate for tags entering elsewhere. A window missing any tracked tag sends the next
//! frame whole, and frames drop back to the search rate once no tag has been seen for `GRACE_S`.
//! Stamps are capture times, and one earlier than the last (a restarted replay) counts as late
//! enough. A frame within half a frame of its due time passes, so a rate equal to the camera's
//! keeps every frame despite stamp jitter.

use crate::detect::{Observation, Window};

/// How long frames stay at the track rate after the last tag seen, seconds.
const GRACE_S: f64 = 0.5;
/// A window reaches at least this far past each tag, pixels.
const MIN_MARGIN_PX: f64 = 64.0;

/// Where to detect in one frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Region {
    Full,
    Window(Window),
}

pub struct Tracker {
    search_interval_s: f64,
    track_interval_s: f64,
    /// Stamp of the last frame offered.
    offered: Option<f64>,
    /// Stamp of the last frame let through.
    passed: Option<f64>,
    /// Stamp of the last whole-frame detection.
    searched: Option<f64>,
    /// Stamp of the last frame with a tag.
    seen: Option<f64>,
    /// Tags of the last frame detected.
    tags: Vec<Observation>,
    /// The last window lacked a tag it was placed for.
    missed: bool,
}

impl Tracker {
    pub fn new(search_rate_hz: f64, track_rate_hz: f64) -> Self {
        Self {
            search_interval_s: 1.0 / search_rate_hz,
            track_interval_s: 1.0 / track_rate_hz,
            offered: None,
            passed: None,
            searched: None,
            seen: None,
            tags: Vec::new(),
            missed: false,
        }
    }

    /// Whether a frame captured at `stamp` goes on to detection.
    pub fn pass(&mut self, stamp: f64) -> bool {
        let half_frame = self
            .offered
            .map_or(0.0, |last| ((stamp - last) / 2.0).max(0.0));
        self.offered = Some(stamp);
        let tracking = self
            .seen
            .is_some_and(|seen| stamp >= seen && stamp - seen < GRACE_S);
        let interval = if tracking {
            self.track_interval_s
        } else {
            self.search_interval_s
        };
        let pass = elapsed(self.passed, stamp + half_frame, interval);
        if pass {
            self.passed = Some(stamp);
        }
        pass
    }

    /// Where to detect in a passed frame of `width` x `height` pixels.
    pub fn region(&self, stamp: f64, width: usize, height: usize) -> Region {
        if self.tags.is_empty()
            || self.missed
            || elapsed(self.searched, stamp, self.search_interval_s)
        {
            return Region::Full;
        }
        Region::Window(window_around(&self.tags, width, height))
    }

    /// The tags detected under `region` in the frame captured at `stamp`.
    pub fn record(&mut self, stamp: f64, region: Region, found: &[Observation]) {
        if !found.is_empty() {
            self.seen = Some(stamp);
        }
        self.missed = match region {
            Region::Full => {
                self.searched = Some(stamp);
                false
            }
            Region::Window(_) => self
                .tags
                .iter()
                .any(|tag| !found.iter().any(|f| f.id == tag.id)),
        };
        self.tags = found.to_vec();
    }
}

fn elapsed(last: Option<f64>, stamp: f64, interval_s: f64) -> bool {
    last.is_none_or(|last| stamp - last >= interval_s || stamp < last)
}

/// Every tag's corners grown by its side, at least `MIN_MARGIN_PX`, clipped to the frame.
fn window_around(tags: &[Observation], width: usize, height: usize) -> Window {
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for tag in tags {
        let margin = tag.side_px.max(MIN_MARGIN_PX);
        for [x, y] in tag.corners_px {
            x0 = x0.min(x - margin);
            y0 = y0.min(y - margin);
            x1 = x1.max(x + margin);
            y1 = y1.max(y + margin);
        }
    }
    let x = (x0.floor().max(0.0) as usize).min(width - 1);
    let y = (y0.floor().max(0.0) as usize).min(height - 1);
    Window {
        x,
        y,
        width: (x1.ceil() as usize + 1).clamp(x + 1, width) - x,
        height: (y1.ceil() as usize + 1).clamp(y + 1, height) - y,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Isometry3;
    use std::ops::Range;

    /// Capture stamp of a 30 fps camera's frame `n`.
    fn t(n: usize) -> f64 {
        n as f64 / 30.0
    }

    fn tag(id: u32, x: f64, y: f64) -> Observation {
        Observation {
            id,
            hamming: 0,
            corners_px: [[x, y], [x + 40.0, y], [x + 40.0, y + 40.0], [x, y + 40.0]],
            camera_from_tag: Isometry3::identity(),
            covariance: None,
            reprojection_px: 0.0,
            side_px: 40.0,
        }
    }

    #[test]
    fn searches_slowly_tracks_in_a_window_and_falls_back_on_a_miss() {
        let mut tracker = Tracker::new(2.2, 40.0);
        let passed = |tracker: &mut Tracker, frames: Range<usize>| {
            frames.filter(|n| tracker.pass(t(*n))).count()
        };

        // nothing seen: a frame every 1/2.2 s, searched whole
        assert_eq!(passed(&mut tracker, 0..30), 3);
        assert_eq!(tracker.region(t(30), 1280, 720), Region::Full);
        tracker.record(t(30), Region::Full, &[tag(7, 600.0, 300.0)]);

        // a tag seen: every frame, in a window around it
        assert!(tracker.pass(t(31)));
        let Region::Window(window) = tracker.region(t(31), 1280, 720) else {
            panic!("a tracked tag gets a window");
        };
        assert_eq!(
            window,
            Window {
                x: 536,
                y: 236,
                width: 169,
                height: 169
            }
        );
        tracker.record(t(31), Region::Window(window), &[tag(7, 610.0, 300.0)]);

        // the whole frame is still searched at the search rate
        assert!(matches!(
            tracker.region(t(40), 1280, 720),
            Region::Window(_)
        ));
        assert_eq!(tracker.region(t(44), 1280, 720), Region::Full);

        // a window that loses the tag sends the next frame whole
        tracker.record(t(33), Region::Window(window), &[]);
        assert_eq!(tracker.region(t(34), 1280, 720), Region::Full);
        tracker.record(t(34), Region::Full, &[]);

        // every frame until half a second after the tag was last seen, then the search rate
        assert_eq!(passed(&mut tracker, 35..46), 11);
        assert_eq!(passed(&mut tracker, 47..77), 2);
    }

    #[test]
    fn a_rate_matching_the_camera_keeps_every_frame_despite_jitter() {
        let jittered = |n: usize| t(n) + if n.is_multiple_of(2) { 0.001 } else { -0.001 };
        let passed = |rate_hz: f64| {
            let mut tracker = Tracker::new(rate_hz, rate_hz);
            (0..30).filter(|n| tracker.pass(jittered(*n))).count()
        };
        assert_eq!(passed(30.0), 30);
        assert_eq!(passed(15.0), 15);
    }
}
