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

//! Stage 5, the uncertainty range: the evidence/bar band an extension narrows round by round, stretched by pressure.

/// Evidence/bar ratio band: >= high accepts, <= low rejects; each end closes linearly from its configured value to 1 over
/// the extension's rounds, stretched by 1/(1-pressure)^rate (so at step k of n: low = 1 - (1 - barely_fail)·(1 - k/n'),
/// high = 1 + (barely_pass - 1)·(1 - k/n'), n' = n / (1 - pressure)^rate).
pub(crate) struct UncertaintyRange {
    low: f64,
    high: f64,
    steps: f64,
}

impl UncertaintyRange {
    pub(crate) fn new(
        config: &crate::gsc_pgo::Config,
        clouds: usize,
        pressure: f64,
    ) -> UncertaintyRange {
        let rounds = (clouds.max(2) - 1) as f64;
        // a probability; at 1 the stretch is infinite and the range stays at its configured ends
        let pressure = if pressure.is_finite() {
            pressure.clamp(0.0, 1.0)
        } else {
            0.0
        };
        UncertaintyRange {
            low: config.barely_fail_uncertainty_range,
            high: config.barely_pass_uncertainty_range,
            steps: rounds
                * (1.0 / (1.0 - pressure)).powf(config.decisive_pressure_rate.max(0.0)),
        }
    }
    /// (low, high) after `step` extension steps (0: the single scan).
    pub(crate) fn at(&self, step: usize) -> (f64, f64) {
        let left = (1.0 - step as f64 / self.steps).max(0.0);
        (
            1.0 - (1.0 - self.low) * left,
            1.0 + (self.high - 1.0) * left,
        )
    }
}

#[cfg(test)]
mod uncertainty_range_tests {
    use super::UncertaintyRange;

    /// The range starts at the configured ratios, closes by the last step at no pressure, and takes twice as long at 50%.
    #[test]
    fn pressure_keeps_the_uncertainty_range_open_longer() {
        let config = crate::gsc_pgo::Config::default();
        // 5 clouds: the single scan and 4 more, so 4 rounds
        let calm = UncertaintyRange::new(&config, 5, 0.0);
        // 1 - (1 - low) is low only to rounding
        let (low, high) = calm.at(0);
        assert!((low - config.barely_fail_uncertainty_range).abs() < 1e-12);
        assert!((high - config.barely_pass_uncertainty_range).abs() < 1e-12);
        assert_eq!(calm.at(4), (1.0, 1.0));
        let pressed = UncertaintyRange::new(&config, 5, 0.5);
        let half = 1.0 + (config.barely_pass_uncertainty_range - 1.0) / 2.0;
        assert!((pressed.at(4).1 - half).abs() < 1e-12);
        assert_eq!(pressed.at(8), (1.0, 1.0));
        for step in 0..8 {
            assert!(pressed.at(step).0 <= calm.at(step).0 && pressed.at(step).1 >= calm.at(step).1);
        }
        // certain pressure: the range never narrows
        let certain = UncertaintyRange::new(&config, 5, 1.0);
        assert!((certain.at(16).0 - config.barely_fail_uncertainty_range).abs() < 1e-12);
        assert!((certain.at(16).1 - config.barely_pass_uncertainty_range).abs() < 1e-12);
    }
}
