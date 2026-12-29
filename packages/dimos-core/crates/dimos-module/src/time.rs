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

//! Module timestamps, elapsed time and timers in the selected graph clock.

use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::lcm_msgs::common_msgs::SampleHeader;
use tokio::sync::watch;

use crate::lcm_msgs::std_msgs::Time;

/// The wall clock as a message stamp.
pub fn now() -> Time {
    let dur = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    Time {
        sec: dur.as_secs().min(i32::MAX as u64) as i32,
        nsec: dur.subsec_nanos() as i32,
    }
}

/// Modules opt in with a #[clock] field. The default source is the host.
#[derive(Clone, Debug, Default)]
pub struct Clock {
    ticks: Option<watch::Sender<State>>,
}

#[derive(Clone, Debug)]
struct State {
    origin: Instant,
    sample: Option<SampleHeader>,
    reset: bool,
}

impl Clock {
    pub fn simulated() -> Self {
        Self {
            ticks: Some(
                watch::channel(State {
                    origin: Instant::now(),
                    sample: None,
                    reset: false,
                })
                .0,
            ),
        }
    }

    /// Zero is a valid acquisition stamp only on the simulation timeline.
    pub fn is_simulated(&self) -> bool {
        self.ticks.is_some()
    }

    pub fn ready(&self) -> bool {
        self.ticks.as_ref().is_none_or(|tx| {
            let state = tx.borrow();
            state.sample.is_some() && !state.reset
        })
    }

    pub fn advance(&self, h: SampleHeader) -> bool {
        let Some(tx) = &self.ticks else {
            return false;
        };
        if h.clock_id.is_empty() || h.epoch < 0 || h.time_ns < 0 || h.sequence < 0 {
            return false;
        }
        tx.send_if_modified(|state| {
            if state.reset {
                return false;
            }
            if let Some(prev) = &state.sample {
                if prev.clock_id != h.clock_id
                    || prev.source_id != h.source_id
                    || h.epoch < prev.epoch
                {
                    return false;
                }
                // A planner or SLAM map cannot safely rewind. Stop its lifecycle and
                // require a new graph instead of pairing old data with new commands.
                if h.epoch != prev.epoch {
                    state.reset = true;
                    return true;
                }
                if h.time_ns <= prev.time_ns {
                    return false;
                }
            }
            state.sample = Some(h);
            true
        })
    }

    pub(crate) async fn reset(&self) {
        if let Some(tx) = &self.ticks {
            let _ = tx.subscribe().wait_for(|state| state.reset).await;
        } else {
            std::future::pending::<()>().await;
        }
    }

    pub fn time_ns(&self) -> i64 {
        match &self.ticks {
            Some(tx) => tx.borrow().sample.as_ref().map_or(0, |h| h.time_ns),
            None => SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
                .min(i64::MAX as u128) as i64,
        }
    }

    pub fn seconds(&self) -> f64 {
        self.time_ns() as f64 / 1e9
    }

    pub fn time(&self) -> Time {
        let ns = self.time_ns();
        Time {
            sec: (ns / 1_000_000_000).min(i32::MAX as i64) as i32,
            nsec: (ns % 1_000_000_000) as i32,
        }
    }

    /// Compare only with other instants from this clock. For CPU profiling use Instant::now().
    pub fn instant(&self) -> Instant {
        match &self.ticks {
            None => Instant::now(),
            Some(tx) => {
                let state = tx.borrow();
                state.origin
                    + Duration::from_nanos(state.sample.as_ref().map_or(0, |h| h.time_ns as u64))
            }
        }
    }

    pub async fn sleep(&self, delay: Duration) {
        if let Some(tx) = &self.ticks {
            let mut rx = tx.subscribe();
            let due = self
                .time_ns()
                .saturating_add(delay.as_nanos().min(i64::MAX as u128) as i64);
            let _ = rx
                .wait_for(|s| !s.reset && s.sample.as_ref().is_some_and(|h| h.time_ns >= due))
                .await;
        } else {
            tokio::time::sleep(delay).await;
        }
    }

    pub fn interval(&self, period: Duration) -> Interval {
        assert!(!period.is_zero());
        Interval {
            clock: self.clone(),
            host: self.ticks.is_none().then(|| tokio::time::interval(period)),
            period,
            next: None,
        }
    }
}

impl crate::module::Route for Clock {
    fn dispatch(&self, data: &[u8]) {
        if let Ok(header) = SampleHeader::decode(data) {
            self.advance(header);
        }
    }
}

pub struct Interval {
    clock: Clock,
    host: Option<tokio::time::Interval>,
    period: Duration,
    next: Option<Instant>,
}

impl Interval {
    pub fn set_missed_tick_behavior(&mut self, behavior: tokio::time::MissedTickBehavior) {
        if let Some(host) = &mut self.host {
            host.set_missed_tick_behavior(behavior);
        }
    }

    /// First tick at the first acquisition. Coalesce missed periods into a single tick.
    pub async fn tick(&mut self) {
        if let Some(host) = &mut self.host {
            host.tick().await;
            return;
        }
        let mut rx = self.clock.ticks.as_ref().unwrap().subscribe();
        let now = {
            let state = rx
                .wait_for(|s| {
                    !s.reset
                        && s.sample.as_ref().is_some_and(|h| {
                            self.next.is_none_or(|due| {
                                s.origin + Duration::from_nanos(h.time_ns as u64) >= due
                            })
                        })
                })
                .await
                .expect("clock owned by interval");
            state.origin + Duration::from_nanos(state.sample.as_ref().unwrap().time_ns as u64)
        };
        let late = now.duration_since(self.next.unwrap_or(now));
        let phase = Duration::from_nanos((late.as_nanos() % self.period.as_nanos()) as u64);
        self.next = Some(now + (self.period - phase));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::module::Route;

    #[tokio::test]
    async fn clock_route_timers_and_epoch_boundary() {
        let clock = Clock::simulated();
        let mut timer = clock.interval(Duration::from_millis(20));
        let tick = |ms, epoch| SampleHeader {
            clock_id: "physics".into(),
            source_id: "sim".into(),
            time_ns: ms * 1_000_000_i64,
            epoch,
            sequence: ms,
            frame_id: String::new(),
        };
        assert!(!clock.ready());
        clock.dispatch(&tick(0, 0).encode());
        assert!(clock.ready());
        timer.tick().await;
        clock.advance(tick(65, 0));
        timer.tick().await;
        assert!(!clock.advance(tick(10, 0)));
        assert_eq!(clock.time().nsec, 65_000_000);
        tokio::select! { biased; _ = timer.tick() => panic!("burst"), _ = tokio::task::yield_now() => {} }
        clock.advance(tick(80, 0));
        timer.tick().await;
        clock.advance(tick(0, 1));
        clock.reset().await;
        assert!(!clock.ready());
    }
}
