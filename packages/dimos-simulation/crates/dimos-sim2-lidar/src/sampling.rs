// Copyright 2026-2027 Dimensional Inc.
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

//! A port of dimos.sim2.sensors.sampling.Acquisition: acquisition cadence in the source clock; duplicates never resample noise.

use crate::constants::NS_PER_SECOND;

pub struct Acquisition {
    pub period_ns: i64,
    last_ns: i64,
    pub next_ns: i64,
}

impl Acquisition {
    pub fn new(hz: f64) -> Result<Acquisition, String> {
        if !hz.is_finite() || hz <= 0.0 {
            return Err("sensor rate must be finite and positive".into());
        }
        Ok(Acquisition {
            period_ns: (NS_PER_SECOND as f64 / hz).round() as i64,
            last_ns: -1,
            next_ns: 0,
        })
    }

    /// Whether `time_ns` makes a new acquisition due; time going back is a restarted simulator.
    pub fn due(&mut self, time_ns: i64) -> Result<bool, String> {
        if time_ns < 0 {
            return Err("negative acquisition time".into());
        }
        if time_ns == self.last_ns {
            return Ok(false);
        }
        if time_ns < self.last_ns {
            self.next_ns = 0;
        }
        self.last_ns = time_ns;
        if time_ns < self.next_ns {
            return Ok(false);
        }
        self.next_ns = (time_ns / self.period_ns + 1) * self.period_ns;
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fires_once_a_period_and_skips_duplicates() {
        let mut acq = Acquisition::new(10.0).unwrap(); // period 100ms
        assert!(acq.due(0).unwrap());
        assert!(!acq.due(0).unwrap(), "a duplicate timestamp never refires");
        assert!(!acq.due(50_000_000).unwrap(), "inside the same period");
        assert!(acq.due(100_000_000).unwrap());
    }

    #[test]
    fn a_clock_that_steps_back_restarts_the_schedule() {
        let mut acq = Acquisition::new(10.0).unwrap();
        assert!(acq.due(500_000_000).unwrap());
        assert!(
            acq.due(10_000_000).unwrap(),
            "earlier time: a restarted sim"
        );
    }

    #[test]
    fn rejects_a_negative_time_and_a_nonpositive_rate() {
        assert!(Acquisition::new(0.0).is_err());
        assert!(Acquisition::new(-1.0).is_err());
        assert!(Acquisition::new(10.0).unwrap().due(-1).is_err());
    }
}
