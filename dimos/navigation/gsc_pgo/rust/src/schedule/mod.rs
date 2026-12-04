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

//! Stage 11, deterministic mode: every job holds until dispatch + ceil(estimate) scans; overshoots are counted.

use crate::keyframes::PoseWithTime;
use crate::state::GscPgo;

/// One landed job's timing for a refit: LET kind, wall seconds, those in scans, its raw estimate, and the inputs the estimate read.
#[derive(Clone, Debug)]
pub struct TimingRecord {
    /// The LET: fast_match, look_alike_count, verification, solve, merge or pressure.
    pub kind: &'static str,
    pub data_time: f64,
    pub seconds: f64,
    pub measured_scans: f64,
    pub estimate_raw_scans: f64,
    pub inputs: Vec<(&'static str, f64)>,
}

#[cfg(feature = "native")]
impl TimingRecord {
    /// As JSON: {"job", "data_time", "seconds", "measured_scans", "estimate_scans", "inputs": {...}} (debug_log "timing").
    pub fn to_json(&self) -> serde_json::Value {
        serde_json::json!({
            "job": self.kind,
            "data_time": self.data_time,
            "seconds": self.seconds,
            "measured_scans": self.measured_scans,
            "estimate_scans": self.estimate_raw_scans,
            "inputs": self.inputs.iter().map(|(k, v)| (k.to_string(), serde_json::json!(v))).collect::<serde_json::Map<_, _>>(),
        })
    }
}

pub mod adoption;
pub mod closure_search;
pub mod heat;
pub mod pressure;

/// A job that ran past its hold: where, its size inputs, estimate vs measured, and how long the scan thread waited (0 live).
#[derive(Clone, Debug)]
pub struct OvershootRecord {
    pub stage: &'static str,
    /// The keyframe the job was about (a closure search's source; a solve's or pressure's newest) and the data time it landed.
    pub keyframe: usize,
    pub data_time: f64,
    /// Its size inputs, as the estimate counts them.
    pub inputs: Vec<(&'static str, f64)>,
    pub estimate_raw_scans: f64,
    pub hold_scans: usize,
    /// Seconds it took, and the data seconds its hold spanned.
    pub measured_s: f64,
    pub spanned_s: f64,
    pub wait_s: f64,
}

/// One LET kind's overshoots: over the run, and since the last warning (`Config::overshoot_warning_interval_s`).
#[derive(Default)]
pub(crate) struct OvershootTally {
    pub(crate) jobs: usize,
    pub(crate) overshoots: usize,
    jobs_since_warning: usize,
    overshoots_since_warning: usize,
}

impl GscPgo {
    /// Count a landed job's overshoot; warn (log only) at most once per `overshoot_warning_interval_s` of data time.
    pub(crate) fn note_overshoot(&mut self, kind: &'static str, overshoot: bool) {
        let tally = self.overshoot_tally.entry(kind).or_default();
        tally.jobs += 1;
        tally.jobs_since_warning += 1;
        if !overshoot {
            return;
        }
        tally.overshoots += 1;
        tally.overshoots_since_warning += 1;
        let now = self.newest_scan_time();
        let due = self
            .last_overshoot_warning
            .is_none_or(|last| now - last >= self.config.overshoot_warning_interval_s);
        if !due {
            return;
        }
        self.last_overshoot_warning = Some(now);
        let counts: Vec<String> = self
            .overshoot_tally
            .iter_mut()
            .filter(|(_, tally)| tally.jobs_since_warning > 0)
            .map(|(kind, tally)| {
                let line = format!(
                    "{kind} {} of {}",
                    tally.overshoots_since_warning, tally.jobs_since_warning
                );
                tally.jobs_since_warning = 0;
                tally.overshoots_since_warning = 0;
                line
            })
            .collect();
        eprintln!(
            "gsc_pgo: WARNING: jobs ran past their deterministic_config estimates (overshoots since the last warning: {}); this machine is slower than the config's, so a replay waits for them and a live run lands them late; a fast-mode run prints a deterministic_config that fits it",
            counts.join(", ")
        );
    }
    /// Every overshoot of the run, in landing order (a report only).
    pub fn overshoot_records(&self) -> &[OvershootRecord] {
        &self.overshoot_records
    }
    /// Per LET kind, its jobs and overshoots over the run (a report only).
    pub fn overshoot_report(&self) -> Vec<(&'static str, usize, usize)> {
        self.overshoot_tally
            .iter()
            .map(|(&kind, tally)| (kind, tally.jobs, tally.overshoots))
            .collect()
    }
}

impl GscPgo {
    /// Count the scan: most jobs hold for advancing scans (stamp newer than any before), the solve for every scan seen.
    pub(crate) fn count_scan(&mut self, pose: &PoseWithTime) {
        self.scans_seen += 1;
        self.scan_time = pose.second;
        if self
            .newest_advancing_time
            .is_none_or(|newest| pose.second > newest)
        {
            self.advancing_scans += 1;
            self.newest_advancing_time = Some(pose.second);
            self.first_advancing_time.get_or_insert(pose.second);
            if !self.closure_searches.is_empty() {
                if self.search_scan_times.is_empty() {
                    self.search_scan_base = self.advancing_scans;
                }
                self.search_scan_times.push_back(pose.second);
            }
        }
        // the running solve's estimate ends at this scan: its data time, to judge an overshoot by
        if let Some(solving) = &mut self.solving {
            if solving.schedule.due_time.is_none() && self.scans_seen >= solving.schedule.due_scan()
            {
                solving.schedule.due_time = Some(pose.second);
            }
        }
    }
    /// The wake callback (`notify_when_solved`) for a finished closure-search job or zip, in fast mode only (deterministic jobs land by their holds).
    pub(crate) fn fast_mode_wake(&self) -> Option<std::sync::Arc<dyn Fn() + Send + Sync>> {
        self.solved.clone().filter(|_| !self.config.deterministic())
    }
    /// Newest advancing scan's data time (-inf before any).
    pub(crate) fn newest_scan_time(&self) -> f64 {
        self.newest_advancing_time.unwrap_or(f64::NEG_INFINITY)
    }
    /// Record measured scans / raw estimate for `runtime_profile`, and the job's `TimingRecord` with its estimate's inputs (diagnostics only).
    pub(crate) fn record_job_ratio(
        &mut self,
        kind: &'static str,
        seconds: f64,
        estimate_raw_scans: f64,
        inputs: Vec<(&'static str, f64)>,
    ) {
        let rate = match self.first_advancing_time {
            Some(first) if self.newest_scan_time() > first => {
                (self.advancing_scans - 1) as f64 / (self.newest_scan_time() - first)
            }
            _ => f64::NAN,
        };
        if estimate_raw_scans > 0.0 && (seconds * rate).is_finite() {
            self.job_ratios
                .push((kind, seconds * rate / estimate_raw_scans));
        }
        self.timing_records.push(TimingRecord {
            kind,
            data_time: self.newest_scan_time(),
            seconds,
            measured_scans: seconds * rate,
            estimate_raw_scans,
            inputs,
        });
    }
    /// `deterministic_config` with each LET scaled by its largest measured/estimated ratio: the smallest scale that fits this run's jobs.
    pub fn suggested_deterministic_config(&self) -> crate::gsc_pgo::DeterministicConfig {
        let mut suggested = self.config.deterministic_config.clone();
        for (_, ratio, _, coefficients) in self.runtime_profile() {
            if !ratio.is_finite() {
                continue;
            }
            for (field, value) in coefficients {
                let slot = match field {
                    "fast_match_scans_fixed_overhead" => {
                        &mut suggested.fast_match_scans_fixed_overhead
                    }
                    "fast_match_scans_per_keyframe" => &mut suggested.fast_match_scans_per_keyframe,
                    "fast_match_scans_per_point" => &mut suggested.fast_match_scans_per_point,
                    "fast_match_scans_per_source_point" => {
                        &mut suggested.fast_match_scans_per_source_point
                    }
                    "look_alike_count_scans_per_candidate" => {
                        &mut suggested.look_alike_count_scans_per_candidate
                    }
                    "look_alike_count_scans_per_place_check" => {
                        &mut suggested.look_alike_count_scans_per_place_check
                    }
                    "verification_scans_fixed_overhead" => {
                        &mut suggested.verification_scans_fixed_overhead
                    }
                    "verification_scans_per_round" => &mut suggested.verification_scans_per_round,
                    "verification_scans_per_round_point" => {
                        &mut suggested.verification_scans_per_round_point
                    }
                    "solve_scans_scale" => &mut suggested.solve_scans_scale,
                    "solve_closure_free_scans_scale" => {
                        &mut suggested.solve_closure_free_scans_scale
                    }
                    "merge_scans_per_keyframe" => &mut suggested.merge_scans_per_keyframe,
                    "pressure_scans_fixed_overhead" => &mut suggested.pressure_scans_fixed_overhead,
                    "pressure_scans_per_keyframe" => &mut suggested.pressure_scans_per_keyframe,
                    "pressure_scans_per_closure" => &mut suggested.pressure_scans_per_closure,
                    "commonality_scans_fixed_overhead" => {
                        &mut suggested.commonality_scans_fixed_overhead
                    }
                    "commonality_scans_per_buffer_loop" => {
                        &mut suggested.commonality_scans_per_buffer_loop
                    }
                    "zip_scans_fixed_overhead" => &mut suggested.zip_scans_fixed_overhead,
                    "zip_scans_per_keyframe" => &mut suggested.zip_scans_per_keyframe,
                    "zip_scans_per_closure" => &mut suggested.zip_scans_per_closure,
                    _ => continue,
                };
                *slot = value;
            }
        }
        suggested
    }
    /// Every landed job's timing record, in landing order (debug_log "timing"; `benchmark/fit_timing.py` refits from them).
    pub fn timing_records(&self) -> &[TimingRecord] {
        &self.timing_records
    }
    /// Every landed job's (kind, measured / estimated scans), in landing order; diagnostics only.
    pub fn job_ratios(&self) -> &[(&'static str, f64)] {
        &self.job_ratios
    }
    pub fn runtime_profile(&self) -> Vec<RuntimeProfileRow> {
        let largest = |values: Vec<f64>| -> f64 {
            values
                .into_iter()
                .filter(|v| v.is_finite())
                .max_by(f64::total_cmp)
                .unwrap_or(f64::NAN)
        };
        let c = &self.config;
        let groups: [ProfileGroup; 8] = [
            (
                "fast_match",
                vec![
                    (
                        "fast_match_scans_fixed_overhead",
                        c.deterministic_config.fast_match_scans_fixed_overhead,
                    ),
                    (
                        "fast_match_scans_per_keyframe",
                        c.deterministic_config.fast_match_scans_per_keyframe,
                    ),
                    (
                        "fast_match_scans_per_point",
                        c.deterministic_config.fast_match_scans_per_point,
                    ),
                    (
                        "fast_match_scans_per_source_point",
                        c.deterministic_config.fast_match_scans_per_source_point,
                    ),
                ],
            ),
            (
                "look_alike_count",
                vec![
                    (
                        "look_alike_count_scans_per_candidate",
                        c.deterministic_config.look_alike_count_scans_per_candidate,
                    ),
                    (
                        "look_alike_count_scans_per_place_check",
                        c.deterministic_config
                            .look_alike_count_scans_per_place_check,
                    ),
                ],
            ),
            (
                "verification",
                vec![
                    (
                        "verification_scans_fixed_overhead",
                        c.deterministic_config.verification_scans_fixed_overhead,
                    ),
                    (
                        "verification_scans_per_round",
                        c.deterministic_config.verification_scans_per_round,
                    ),
                    (
                        "verification_scans_per_round_point",
                        c.deterministic_config.verification_scans_per_round_point,
                    ),
                ],
            ),
            (
                "solve",
                vec![
                    (
                        "solve_scans_scale",
                        c.deterministic_config.solve_scans_scale,
                    ),
                    (
                        "solve_closure_free_scans_scale",
                        c.deterministic_config.solve_closure_free_scans_scale,
                    ),
                ],
            ),
            (
                "merge",
                vec![(
                    "merge_scans_per_keyframe",
                    c.deterministic_config.merge_scans_per_keyframe,
                )],
            ),
            (
                "pressure",
                vec![
                    (
                        "pressure_scans_fixed_overhead",
                        c.deterministic_config.pressure_scans_fixed_overhead,
                    ),
                    (
                        "pressure_scans_per_keyframe",
                        c.deterministic_config.pressure_scans_per_keyframe,
                    ),
                    (
                        "pressure_scans_per_closure",
                        c.deterministic_config.pressure_scans_per_closure,
                    ),
                ],
            ),
            (
                "commonality",
                vec![
                    (
                        "commonality_scans_fixed_overhead",
                        c.deterministic_config.commonality_scans_fixed_overhead,
                    ),
                    (
                        "commonality_scans_per_buffer_loop",
                        c.deterministic_config.commonality_scans_per_buffer_loop,
                    ),
                ],
            ),
            (
                "zip",
                vec![
                    (
                        "zip_scans_fixed_overhead",
                        c.deterministic_config.zip_scans_fixed_overhead,
                    ),
                    (
                        "zip_scans_per_keyframe",
                        c.deterministic_config.zip_scans_per_keyframe,
                    ),
                    (
                        "zip_scans_per_closure",
                        c.deterministic_config.zip_scans_per_closure,
                    ),
                ],
            ),
        ];
        groups
            .into_iter()
            .map(|(name, coefficients)| {
                let ratios: Vec<f64> = self
                    .job_ratios
                    .iter()
                    .filter(|(k, _)| *k == name)
                    .map(|&(_, ratio)| ratio)
                    .collect();
                let count = ratios.len();
                let ratio = largest(ratios);
                let suggested = coefficients
                    .into_iter()
                    .map(|(field, value)| (field, value * ratio))
                    .collect();
                (name, ratio, count, suggested)
            })
            .collect()
    }
}

/// Scans a job holds: its estimate rounded up, at least one.
pub(crate) fn hold_scans(estimate_raw_scans: f64) -> usize {
    if estimate_raw_scans.is_finite() {
        (estimate_raw_scans.ceil() as usize).max(1)
    } else {
        1
    }
}

/// `runtime_profile` row: job kind, largest measured/estimated ratio, job count, suggested coefficients.
pub type RuntimeProfileRow = (&'static str, f64, usize, Vec<(&'static str, f64)>);
/// Job kind and its coefficients.
type ProfileGroup = (&'static str, Vec<(&'static str, f64)>);
