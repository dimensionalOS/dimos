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

//! Acquisition cadence in the source clock, ported one-to-one from `sim2/sensors/sampling.py`'s `Acquisition`.

// Nanoseconds per second: a unit conversion, not a tuning knob.
const NS_PER_SECOND: f64 = 1_000_000_000.0;

pub struct Acquisition {
    period_ns: i64,
    last_ns: i64,
    next_ns: i64,
}

impl Acquisition {
    pub fn new(hz: f64) -> Result<Acquisition, String> {
        if !hz.is_finite() || hz <= 0.0 {
            return Err("sensor rate must be finite and positive".into());
        }
        Ok(Acquisition {
            period_ns: (NS_PER_SECOND / hz).round() as i64,
            last_ns: -1,
            next_ns: 0,
        })
    }

    /// Whether `measured_ns` (a sample's wall/sim stamp) makes a new acquisition due.
    pub fn due(&mut self, measured_ns: i64) -> Result<bool, String> {
        if measured_ns < 0 {
            return Err("negative acquisition time".into());
        }
        if measured_ns == self.last_ns {
            return Ok(false);
        }
        // Time going back is a restarted simulator, which starts its own timeline.
        if measured_ns < self.last_ns {
            self.next_ns = 0;
        }
        self.last_ns = measured_ns;
        if measured_ns < self.next_ns {
            return Ok(false);
        }
        self.next_ns = (measured_ns / self.period_ns + 1) * self.period_ns;
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fires_once_per_period_and_skips_a_repeated_stamp() {
        let mut acq = Acquisition::new(10.0).unwrap(); // period 100_000_000 ns
        assert!(acq.due(0).unwrap());
        assert!(!acq.due(0).unwrap(), "a repeated stamp is not due again");
        assert!(!acq.due(50_000_000).unwrap(), "inside the same period");
        assert!(acq.due(100_000_000).unwrap(), "the next period is due");
    }

    #[test]
    fn a_clock_going_backward_restarts_the_schedule() {
        let mut acq = Acquisition::new(10.0).unwrap();
        assert!(acq.due(200_000_000).unwrap());
        assert!(
            acq.due(0).unwrap(),
            "a rewound clock is a restart, so it is due again"
        );
    }

    #[test]
    fn rejects_an_invalid_rate() {
        assert!(Acquisition::new(0.0).is_err());
        assert!(Acquisition::new(-1.0).is_err());
        assert!(Acquisition::new(f64::NAN).is_err());
    }

    #[test]
    fn rejects_negative_time() {
        let mut acq = Acquisition::new(10.0).unwrap();
        assert!(acq.due(-1).is_err());
    }
}
