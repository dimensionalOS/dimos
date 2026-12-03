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

//! Closure search as two stages of logical-execution-time jobs: scan-context buffer -> fast match -> (if uncertain)
//! verification buffer -> rounds. Jobs land at dispatch + ceil(estimate) scans (deterministic) or on finish (fast).

use crate::schedule::hold_scans;

use crate::gsc_pgo::{ClosureSearch, ClosureSearchResult, GscPgo, SearchStage};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Condvar, Mutex};

/// Extension rounds started, their summed estimates (scans), and the outcome once finished.
#[derive(Default)]
struct ProgressState {
    rounds: usize,
    round_scans: f64,
    stage: Option<SearchStage>,
}

/// A search's progress, shared with the thread running it.
#[derive(Default)]
pub struct SearchProgress {
    state: Mutex<ProgressState>,
    changed: Condvar,
}

impl SearchProgress {
    pub(crate) fn round_started(&self, estimate_scans: f64) {
        let mut state = self.state.lock().expect("search progress");
        state.rounds += 1;
        state.round_scans += estimate_scans;
        drop(state);
        self.changed.notify_all();
    }
    fn rounds(&self) -> (usize, f64) {
        let state = self.state.lock().expect("search progress");
        (state.rounds, state.round_scans)
    }
    fn finish(&self, stage: SearchStage) {
        self.state.lock().expect("search progress").stage = Some(stage);
        self.changed.notify_all();
    }
    /// (rounds started, finished).
    fn snapshot(&self) -> (usize, bool) {
        let state = self.state.lock().expect("search progress");
        (state.rounds, state.stage.is_some())
    }
    fn take_stage(&self) -> Option<SearchStage> {
        self.state.lock().expect("search progress").stage.take()
    }
    /// Block until the progress differs from `seen`.
    fn wait_past(&self, seen: (usize, bool)) {
        let state = self.state.lock().expect("search progress");
        let _unchanged = self
            .changed
            .wait_while(state, |now| (now.rounds, now.stage.is_some()) == seen)
            .expect("search progress");
    }
}

pub(crate) type Work = Box<dyn FnOnce() + Send>;

/// Threads that take work in the order it was sent.
pub struct SearchPool {
    jobs: Sender<Work>,
    _workers: Vec<std::thread::JoinHandle<()>>,
}

impl SearchPool {
    pub(crate) fn new(workers: usize, name: &str) -> SearchPool {
        let (jobs, queue) = channel::<Work>();
        let queue: Arc<Mutex<Receiver<Work>>> = Arc::new(Mutex::new(queue));
        let workers = (0..workers.max(1))
            .map(|i| {
                let queue = queue.clone();
                std::thread::Builder::new()
                    .name(format!("{name}-{i}"))
                    .spawn(move || loop {
                        let next = queue.lock().expect("search queue").recv();
                        let Ok(work) = next else {
                            return;
                        };
                        work();
                    })
                    .expect("spawn closure search worker")
            })
            .collect();
        SearchPool {
            jobs,
            _workers: workers,
        }
    }
    pub(crate) fn send(&self, work: Work) {
        self.jobs
            .send(work)
            .expect("closure search workers stopped");
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum JobKind {
    FastMatch,
    Verification,
}

/// A dispatched job: dispatch number, advancing scans and data time at dispatch, raw estimate, earlier stage's seconds.
pub struct SearchJob {
    kind: JobKind,
    progress: Arc<SearchProgress>,
    order: u64,
    dispatch_scan: usize,
    /// `scans_seen` at dispatch, for diagnostics.
    dispatch_scans_seen: usize,
    dispatch_time: f64,
    estimate_raw_scans: f64,
    earlier_s: f64,
    /// Its hold passed while still running in a non-waiting run (lands late).
    late: std::cell::Cell<bool>,
    /// Seconds the scan thread waited for it past its hold.
    waited_s: std::cell::Cell<f64>,
}

impl SearchJob {
    /// Raw estimate (scans) including the charges reported so far (verification rounds; a fast match's look-alike
    /// count); `rounds` is the count the caller read.
    fn estimate_raw_scans(&self, rounds: usize) -> f64 {
        let (counted, round_scans) = self.progress.rounds();
        // newer rounds only raise the hold, so reading the newer sum is safe
        let round_scans = if counted >= rounds { round_scans } else { 0.0 };
        self.estimate_raw_scans + round_scans
    }
    fn estimate_scans(&self, rounds: usize) -> usize {
        hold_scans(self.estimate_raw_scans(rounds))
    }
}

impl GscPgo {
    /// End of data: run and land every outstanding and buffered job, waiting for each.
    pub fn land_remaining_closure_search(&mut self) {
        loop {
            if !self.closure_searches.is_empty() {
                self.land_due_closure_searches(true, true);
            }
            self.fill_workers();
            if self.closure_searches.is_empty() {
                return;
            }
        }
    }
    /// Fast matches that ran past the data time their estimate spanned.
    pub fn closure_search_overshoots(&self) -> usize {
        self.closure_search_overshoots
    }
    pub fn verification_overshoots(&self) -> usize {
        self.verification_overshoots
    }
    pub fn closure_search_wait_s(&self) -> f64 {
        self.closure_search_wait_s
    }
    pub fn buffer_drops(&self) -> (usize, usize) {
        (self.sc_dropped, self.verification_dropped)
    }
    /// Whether a closure search is running, held or buffered.
    /// Fast matches dispatched so far.
    pub fn fast_matches_dispatched(&self) -> u64 {
        self.search_order
    }
    pub fn closure_search_running(&self) -> bool {
        !self.closure_searches.is_empty()
            || !self.sc_buffer.is_empty()
            || !self.verification_buffer.is_empty()
    }
    fn jobs_of(&self, kind: JobKind) -> usize {
        self.closure_searches
            .iter()
            .filter(|job| job.kind == kind)
            .count()
    }
    /// Move the waiting proposal into the scan-context buffer.
    pub(crate) fn buffer_waiting_proposal(&mut self) {
        if let Some(proposal) = self.waiting_proposal.take() {
            self.sc_arrivals += 1;
            self.sc_buffer.push((proposal, self.sc_arrivals));
        }
    }
    /// Free workers take the best buffered entries, then each buffer drops its worst past its size.
    pub(crate) fn fill_workers(&mut self) {
        while self.jobs_of(JobKind::FastMatch) < self.config.fast_match_workers
            && !self.sc_buffer.is_empty()
        {
            // lowest scan-context distance, ties by arrival
            let best = (0..self.sc_buffer.len())
                .min_by(|&a, &b| {
                    let (pa, oa) = (&self.sc_buffer[a].0, self.sc_buffer[a].1);
                    let (pb, ob) = (&self.sc_buffer[b].0, self.sc_buffer[b].1);
                    pa.similarity.total_cmp(&pb.similarity).then(oa.cmp(&ob))
                })
                .expect("not empty");
            let (proposal, _) = self.sc_buffer.remove(best);
            self.waiting_proposal = Some(proposal);
            self.dispatch_closure_search(JobKind::FastMatch);
        }
        while self.sc_buffer.len() > self.config.sc_buffer_size {
            let worst = (0..self.sc_buffer.len())
                .max_by(|&a, &b| {
                    let (pa, oa) = (&self.sc_buffer[a].0, self.sc_buffer[a].1);
                    let (pb, ob) = (&self.sc_buffer[b].0, self.sc_buffer[b].1);
                    pa.similarity.total_cmp(&pb.similarity).then(oa.cmp(&ob))
                })
                .expect("not empty");
            let (proposal, _) = self.sc_buffer.remove(worst);
            let mut diag = proposal.diag;
            diag.outcome = "sc_dropped";
            self.sc_dropped += 1;
            self.record_search(diag);
        }
        while self.jobs_of(JobKind::Verification) < self.config.verification_workers
            && !self.verification_buffer.is_empty()
        {
            let best = self.verification_rank(true);
            let (pending, order) = self.verification_buffer.remove(best);
            self.dispatch_verification(pending, order);
        }
        while self.verification_buffer.len() > self.config.verification_buffer_slots {
            let worst = self.verification_drop();
            let (pending, _) = self.verification_buffer.remove(worst);
            self.verification_dropped += 1;
            self.finish_closure_search(ClosureSearchResult::dropped(*pending));
        }
    }
    /// Index of the best verification entry: the highest log posterior odds after its single scan (the statistic the
    /// verification decides on), earlier dispatch winning ties.
    fn verification_rank(&self, best: bool) -> usize {
        let entries = self.verification_entries();
        if best {
            best_verification(&entries)
        } else {
            drop_verification(&entries, &[], 0)
        }
    }
    /// Index of the verification entry to drop (`drop_verification`), against the committed closures' ends.
    fn verification_drop(&self) -> usize {
        let committed: Vec<(usize, usize)> = (0..self.committed_closures.len())
            .map(|i| {
                (
                    self.committed_closures.fixed(i).target_id,
                    self.committed_closures.fixed(i).source_id,
                )
            })
            .collect();
        drop_verification(
            &self.verification_entries(),
            &committed,
            2 * self.config.target_half_range(1),
        )
    }
    /// Each buffered verification's (odds, dispatch order, (target, source)).
    fn verification_entries(&self) -> Vec<(f64, u64, (usize, usize))> {
        self.verification_buffer
            .iter()
            .map(|(pending, order)| {
                (
                    pending.odds,
                    *order,
                    (pending.search.target_idx, pending.diag.source_id),
                )
            })
            .collect()
    }
    fn dispatch_closure_search(&mut self, kind: JobKind) {
        let Some(mut search) = self.begin_closure_search() else {
            return;
        };
        let progress = Arc::new(SearchProgress::default());
        search.progress = Some(progress.clone());
        let (estimate_raw_scans, source_points, target_points) =
            self.fast_match_estimate_raw_scans(&search);
        search.diag.dispatch_source_points = source_points;
        search.diag.dispatch_target_points = target_points;
        let finish = progress.clone();
        let workers = self.config.fast_match_workers;
        self.search_pool
            .get_or_insert_with(|| SearchPool::new(workers, "gsc-fast-match"))
            .send(Box::new(move || finish.finish(search.run_stage())));
        self.search_order += 1;
        let order = self.search_order;
        self.push_job(kind, progress, order, estimate_raw_scans, 0.0);
    }
    /// `order`: its fast match's dispatch number.
    fn dispatch_verification(
        &mut self,
        mut pending: Box<crate::gsc_pgo::PendingExtension>,
        order: u64,
    ) {
        let progress = Arc::new(SearchProgress::default());
        pending.search.progress = Some(progress.clone());
        pending.diag.verification_scan_index_dispatched = self.scans_seen;
        let earlier_s = pending.fast_s;
        let finish = progress.clone();
        let workers = self.config.verification_workers;
        self.verification_pool
            .get_or_insert_with(|| SearchPool::new(workers, "gsc-verification"))
            .send(Box::new(move || {
                finish.finish(SearchStage::Done(pending.run()))
            }));
        let estimate_raw_scans = self
            .config
            .deterministic_config
            .verification_scans_fixed_overhead;
        self.push_job(
            JobKind::Verification,
            progress,
            order,
            estimate_raw_scans,
            earlier_s,
        );
    }
    fn push_job(
        &mut self,
        kind: JobKind,
        progress: Arc<SearchProgress>,
        order: u64,
        estimate_raw_scans: f64,
        earlier_s: f64,
    ) {
        self.closure_searches.push_back(SearchJob {
            kind,
            progress,
            order,
            dispatch_scan: self.advancing_scans,
            dispatch_scans_seen: self.scans_seen,
            dispatch_time: self.newest_scan_time(),
            estimate_raw_scans,
            earlier_s,
            late: std::cell::Cell::new(false),
            waited_s: std::cell::Cell::new(0.0),
        });
    }
    /// Whether `job`'s hold has passed with `rounds` rounds started.
    fn hold_passed(&self, job: &SearchJob, rounds: usize) -> bool {
        self.advancing_scans >= job.dispatch_scan + job.estimate_scans(rounds)
    }
    /// Land finished jobs whose hold passed (all if `now`; `wait` blocks on unfinished) in due order; returns count.
    pub(crate) fn land_due_closure_searches(&mut self, wait: bool, now: bool) -> usize {
        let hold = self.config.deterministic() && !now;
        // (due scan, dispatch number, kind)
        let mut due: Vec<(usize, u64, u8)> = Vec::new();
        let mut waited_s = 0.0;
        for job in &self.closure_searches {
            loop {
                let seen = job.progress.snapshot();
                let (rounds, done) = seen;
                if hold && !self.hold_passed(job, rounds) {
                    break;
                }
                if done {
                    due.push((
                        job.dispatch_scan + job.estimate_scans(rounds),
                        job.order,
                        job.kind as u8,
                    ));
                    break;
                }
                if !wait {
                    job.late.set(hold);
                    break;
                }
                // replay is ahead: wait for it to finish or start another round (which moves its hold)
                let started = std::time::Instant::now();
                job.progress.wait_past(seen);
                let waited = started.elapsed().as_secs_f64();
                job.waited_s.set(job.waited_s.get() + waited);
                waited_s += waited;
            }
        }
        self.closure_search_wait_s += waited_s;
        due.sort();
        for &(_, order, kind) in &due {
            let index = self
                .closure_searches
                .iter()
                .position(|job| job.order == order && job.kind as u8 == kind)
                .expect("a due job is out");
            let job = self
                .closure_searches
                .remove(index)
                .expect("index found above");
            self.land_closure_search(job);
        }
        self.trim_search_scan_times();
        due.len()
    }
    /// Apply a finished job: record schedule and overshoot, then finish it or buffer it for verification.
    fn land_closure_search(&mut self, job: SearchJob) {
        let (rounds, _) = job.progress.snapshot();
        let estimate_scans = job.estimate_scans(rounds);
        let estimate_raw_scans = job.estimate_raw_scans(rounds);
        let mut stage = job
            .progress
            .take_stage()
            .expect("a landing job has finished");
        let handed_on_s = match &stage {
            SearchStage::Extend(pending) => Some(pending.fast_s),
            SearchStage::Done(_) => None,
        };
        let diag = match &mut stage {
            SearchStage::Done(result) => &mut result.diag,
            SearchStage::Extend(pending) => &mut pending.diag,
        };
        // this job's own seconds (lookup + search, up to a hand-off)
        let lookup = if job.kind == JobKind::Verification || !diag.cost_lookup_s.is_finite() {
            0.0
        } else {
            diag.cost_lookup_s
        };
        let seconds = lookup + handed_on_s.unwrap_or(diag.cost_search_s - job.earlier_s);
        // data time from dispatch to the hold's end scan (None if data ended first)
        let due = (job.dispatch_scan + estimate_scans).saturating_sub(self.search_scan_base);
        let spanned = self
            .search_scan_times
            .get(due)
            .map(|time| time - job.dispatch_time);
        // a fast match's look-alike count is its own estimate: each part's ratio against its own charge
        if job.kind == JobKind::FastMatch {
            let (count_s, count_scans) = (
                diag.look_alike_count_s,
                diag.look_alike_count_estimate_scans,
            );
            let inputs = vec![
                ("source_points", diag.dispatch_source_points as f64),
                ("target_points", diag.dispatch_target_points as f64),
                (
                    "map_keyframes",
                    if diag.cost_lookup_s > 0.0 {
                        diag.map_keyframes as f64
                    } else {
                        0.0
                    },
                ),
                ("handed_on", handed_on_s.is_some() as u8 as f64),
                ("look_alike_fits", diag.look_alike_fits as f64),
                ("icp_s", diag.cost_icp_s),
            ];
            self.record_job_ratio(
                "fast_match",
                seconds - count_s,
                job.estimate_raw_scans,
                inputs,
            );
            if count_s > 0.0 {
                let inputs = vec![
                    ("scored", diag.look_alike_scored as f64),
                    ("place_checks", diag.look_alike_place_checks as f64),
                ];
                self.record_job_ratio("look_alike_count", count_s, count_scans, inputs);
            }
        } else {
            self.record_job_ratio("verification", seconds, estimate_raw_scans, vec![]);
        }
        // ran past the data time its hold spanned, or was still running when due
        let overshoot = self.config.deterministic()
            && (spanned.is_some_and(|spanned| seconds > spanned) || job.late.get());
        if job.kind == JobKind::Verification {
            diag.verification_estimate_raw_scans = estimate_raw_scans;
            diag.verification_estimate_scans = estimate_scans;
            diag.verification_overshoot = overshoot;
        } else {
            diag.scan_index_dispatched = job.dispatch_scans_seen;
            diag.estimate_raw_scans = estimate_raw_scans;
            diag.estimate_scans = estimate_scans;
            diag.search_overshoot = overshoot;
        }
        self.note_overshoot(
            match job.kind {
                JobKind::Verification => "verification",
                JobKind::FastMatch => "fast_match",
            },
            overshoot,
        );
        if overshoot {
            let stage = match job.kind {
                JobKind::Verification => "verification",
                JobKind::FastMatch => "fast_match",
            };
            let mut inputs = vec![
                ("source_points", diag.dispatch_source_points as f64),
                ("target_points", diag.dispatch_target_points as f64),
                ("map_keyframes", diag.map_keyframes as f64),
                ("look_alike_scored", diag.look_alike_scored as f64),
                (
                    "look_alike_place_checks",
                    diag.look_alike_place_checks as f64,
                ),
            ];
            if job.kind == JobKind::Verification {
                inputs.push(("rounds", rounds as f64));
                inputs.push(("look_alike_fits", diag.look_alike_fits as f64));
            }
            self.overshoot_records
                .push(crate::schedule::OvershootRecord {
                    stage,
                    keyframe: diag.source_id,
                    data_time: self.newest_scan_time(),
                    inputs,
                    estimate_raw_scans,
                    hold_scans: estimate_scans,
                    measured_s: seconds,
                    spanned_s: spanned.unwrap_or(f64::NAN),
                    wait_s: job.waited_s.get(),
                });
            let count = if job.kind == JobKind::Verification {
                self.verification_overshoots += 1;
                self.verification_overshoots
            } else {
                self.closure_search_overshoots += 1;
                self.closure_search_overshoots
            };
            eprintln!(
                "gsc_pgo: CLOSURE {} OVERSHOOT #{count}: keyframe {} onto {} took {seconds:.3}s, past the {:.3}s of data its estimate of {estimate_raw_scans:.3} vs ({estimate_scans} scans) spanned",
                match job.kind {
                    JobKind::Verification => "VERIFICATION",
                    JobKind::FastMatch => "FAST MATCH",
                },
                diag.source_id,
                diag.target_id,
                spanned.unwrap_or(f64::NAN),
            );
        }
        match stage {
            SearchStage::Done(result) => self.finish_closure_search(result),
            SearchStage::Extend(pending) => self.verification_buffer.push((pending, job.order)),
        }
    }
    /// Drop the scan times older than every out job's dispatch.
    fn trim_search_scan_times(&mut self) {
        let Some(oldest) = self
            .closure_searches
            .iter()
            .map(|job| job.dispatch_scan)
            .min()
        else {
            self.search_scan_times.clear();
            return;
        };
        while self.search_scan_base <= oldest && !self.search_scan_times.is_empty() {
            self.search_scan_times.pop_front();
            self.search_scan_base += 1;
        }
    }
    /// Fast-match estimate (raw scans) at dispatch, with the source and target points it counted.
    fn fast_match_estimate_raw_scans(&self, search: &ClosureSearch) -> (f64, usize, usize) {
        let config = &self.config;
        let resolution = config.submap_resolution;
        let points = |k: usize| {
            search
                .key_poses
                .get(k)
                .body_cloud
                .as_ref()
                .map_or(0, |body| {
                    self.keyframe_clouds
                        .get(k, body)
                        .voxelized(resolution)
                        .len()
                })
        };
        let (source_idx, target_idx) = (search.diag.source_id, search.target_idx);
        let half_range = config.target_half_range(1);
        let source_points = points(source_idx);
        let target_points = (target_idx.saturating_sub(half_range)
            ..=(target_idx + half_range).min(search.key_poses.len() - 1))
            .map(points)
            .sum::<usize>();
        let (source, target) = (source_points.max(1) as f64, target_points.max(2) as f64);
        // lookup grows with the map (none when no scan-context lookup ran)
        let lookup = if search.diag.cost_lookup_s > 0.0 {
            config.deterministic_config.fast_match_scans_per_keyframe
                * search.diag.map_keyframes as f64
        } else {
            0.0
        };
        let scans = config.deterministic_config.fast_match_scans_fixed_overhead
            + lookup
            + config.deterministic_config.fast_match_scans_per_point * (source + target)
            + config
                .deterministic_config
                .fast_match_scans_per_source_point
                * source;
        (scans, source_points, target_points)
    }
}

/// Index of the entry (odds, dispatch order, ends) with the highest odds, earlier dispatch winning ties.
fn best_verification(entries: &[(f64, u64, (usize, usize))]) -> usize {
    (0..entries.len())
        .max_by(|&a, &b| {
            entries[a]
                .0
                .total_cmp(&entries[b].0)
                .then(entries[b].1.cmp(&entries[a].1))
        })
        .expect("not empty")
}

/// Index of the entry to drop from a full verification buffer: first one whose pass group is already represented (by a
/// committed closure or another buffered entry, `edges::in_pass_group_of` at `span`), since the solve counts the whole
/// group as one measurement and it adds none; among those, or among all if none, the lowest odds, later dispatch first.
fn drop_verification(
    entries: &[(f64, u64, (usize, usize))],
    committed: &[(usize, usize)],
    span: usize,
) -> usize {
    let represented = |i: usize| {
        let others: Vec<(usize, usize)> = committed
            .iter()
            .copied()
            .chain(
                entries
                    .iter()
                    .enumerate()
                    .filter(|&(k, _)| k != i)
                    .map(|(_, e)| e.2),
            )
            .collect();
        span > 0 && crate::solve::edges::in_pass_group_of(entries[i].2, &others, span)
    };
    let lowest = |pool: &mut dyn Iterator<Item = usize>| {
        pool.min_by(|&a, &b| {
            entries[a]
                .0
                .total_cmp(&entries[b].0)
                .then(entries[b].1.cmp(&entries[a].1))
        })
    };
    lowest(&mut (0..entries.len()).filter(|&i| represented(i)))
        .or_else(|| lowest(&mut (0..entries.len())))
        .expect("not empty")
}

#[cfg(test)]
mod verification_buffer_tests {
    use super::{best_verification, drop_verification};

    /// The queue takes the highest log posterior odds first (whatever the old single-scan ratio said), earlier on ties.
    #[test]
    fn verification_runs_the_likeliest_place_first() {
        let entries = [
            (2.5, 1, (100, 900)),
            (7.0, 2, (300, 950)),
            (7.0, 3, (500, 990)),
            (-1.0, 4, (700, 999)),
        ];
        assert_eq!(best_verification(&entries), 1);
    }

    /// A full buffer drops a match whose pass group is already represented before any new one, even a likelier one;
    /// with none represented it drops the lowest odds.
    #[test]
    fn a_full_buffer_drops_a_represented_pass_group_first() {
        let span = 10;
        // entry 0 is new (no closure near both its ends); entry 1 sits in a committed closure's pass group
        let committed = [(304, 948)];
        let entries = [
            (-1.0, 1, (100, 900)),
            (6.0, 2, (300, 950)),
            (3.0, 3, (700, 999)),
        ];
        assert_eq!(drop_verification(&entries, &committed, span), 1);
        // two buffered matches of one pass pair represent each other: the less likely one goes
        let paired = [
            (4.0, 1, (100, 900)),
            (2.0, 2, (105, 906)),
            (-3.0, 3, (700, 999)),
        ];
        assert_eq!(drop_verification(&paired, &[], span), 1);
        // no group represented: the lowest odds, the later one on a tie
        let separate = [
            (4.0, 1, (100, 900)),
            (-2.0, 2, (300, 950)),
            (-2.0, 3, (700, 999)),
        ];
        assert_eq!(drop_verification(&separate, &[], span), 2);
        // a closure that shares only one end is another pass group
        assert_eq!(drop_verification(&entries, &[(304, 200)], span), 0);
    }
}
