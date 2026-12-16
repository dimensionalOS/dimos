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

//! A sim sensor's clock (sim.py's WorldMirror.ticks and SimSensor.on_time): wall-clock ticks at its rate, and whether a reading stamped with world time is near enough wall time to send.

use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// Wall seconds since the epoch.
pub fn wall_now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64()
}

/// Ticks `period` apart on their schedule, the first at once (sim.py's wall_ticks); one more than a period late skips the ticks it missed, so the rate holds whatever a sleep overran.
pub struct Ticks {
    period: Duration,
    due: Instant,
}

/// The shortest sleep: an eighth of a short wait alone would never arrive.
const SHORTEST_SLEEP: Duration = Duration::from_micros(500);

impl Ticks {
    pub fn new(rate_hz: f64) -> Ticks {
        Ticks {
            period: Duration::from_secs_f64(1.0 / rate_hz),
            due: Instant::now(),
        }
    }

    /// Block until the next tick.
    pub fn wait(&mut self) {
        // Short sleeps, an eighth of what is left: macOS lets a background process's sleep overrun by several times its length.
        while let Some(remaining) = self.due.checked_duration_since(Instant::now()) {
            if remaining.is_zero() {
                break;
            }
            std::thread::sleep((remaining / 8).max(SHORTEST_SLEEP));
        }
        self.due += self.period;
        if let Some(late) = Instant::now().checked_duration_since(self.due) {
            // On to the next tick of its schedule, skipping the ones it missed.
            self.due += self.period * late.as_nanos().div_ceil(self.period.as_nanos()) as u32;
        }
    }
}

/// Whether readings of one stream are on time, warning once each time they stop being.
pub struct OnTime {
    stream: &'static str,
    frame: String,
    late: bool,
}

impl OnTime {
    pub fn new(stream: &'static str, frame: &str) -> OnTime {
        OnTime {
            stream,
            frame: frame.to_string(),
            late: false,
        }
    }

    /// Whether a reading stamped `stamp` is within `tolerance` of wall time: one that is not, the real sensor would have missed.
    pub fn check(&mut self, stamp: f64, tolerance: f64) -> bool {
        let off = wall_now() - stamp;
        if off.abs() <= tolerance {
            self.late = false;
            return true;
        }
        if !self.late {
            self.late = true;
            tracing::warn!(
                "{} {}: the world is {off:.3} s off wall time, so its readings are dropped until it is back",
                self.frame,
                self.stream
            );
        }
        false
    }
}
