# GSC benchmark

Replays the recordings in `recordings.json` through `pgo-eval` and scores each run against ground truth.

```sh
# A/B: this working tree (built first) vs a git rev, every recording
python dimos/navigation/gsc_pgo/benchmark/benchmark.py run --build --base gsc_stable_0.0.6 --out runs/ab
# one recording, a given binary, Jetson timings, one setting changed
python dimos/navigation/gsc_pgo/benchmark/benchmark.py run --recordings small_l1 --binary path/to/pgo-eval \
    --timing jetson --config '{"closure_gnc_inlier_probability": 0.99}' --out runs/x
# precomputed scan context (the default for GSC work): candidates made once per map into the cache dir, then every
# run takes them, so GSC runs and is timed without scan context
python dimos/navigation/gsc_pgo/benchmark/benchmark.py run --build --closure-candidates ~/.cache/dimos/gsc_candidates \
    --out runs/x
# rescore (writes runs/ab/scores.json and prints cand vs base per map)
python dimos/navigation/gsc_pgo/benchmark/benchmark.py score runs/ab
```

Output: `<out>/cand/<map>/` and `<out>/base/<map>/` (`config.json`, `a.json`, `a.kf`, `a.kf.closures`, `a.kf.edges`,
`solve.jsonl`, `a.log`, `run.log`, `summary.json`), and `<out>/scores.json` keyed `"<side>/<map>"`: GT error of the
final map and live (median, p95), raw odometry error, AprilTag spread (raw / final / live) where the recording has tags,
closures committed / kept, per-job overshoots, speed (x real time).

## Modes

- Deterministic (`config.json`'s default): every job is held to its estimate in scans, so a run gives the same graph on
  any machine; the replay waits for a job past its hold. A lower bound approximation of the robot.
- Non-deterministic (`run --nondeterministic`): a real robot running as fast as possible. Scans arrive at their recorded
  times (1x real time), every job runs on the real worker pools and lands when it is done (mode fast, `pgo-eval --live`).
  Not reproducible run to run, and it takes as long as the recording (plus its stationary tail: the same last scan in
  real time until no solve, merge or closure search is left, at most `--stationary-tail-s`).

## Precomputed scan context

Scan context is its own module (`dimos/navigation/scan_context`); GSC takes its closure candidates. `run
--closure-candidates DIR` makes each map's candidates once (a pgo-eval run with `--keyframe-clouds`, then
`scan-context-offline`) into `DIR/<map>_<key>.candidates.bin`, keyed by the whole config (each query's look-alike walk
is as deep as the pressure GSC had at that keyframe asks, as the live module's is), and every run takes that file (`pgo-eval --closure-candidates`). The deterministic estimates then
charge no scan context work (no lookup, no look-alike candidate scoring), only GSC's own. A base rev older than the flag
can't take it.

## Configs

Each run's config is `config.json` (`{"mode": "deterministic"}`: every job is held to its estimate, so the graph is
the same on any machine) | the timing file | `--config`. One config for every recording. `{"mode": "fast"}` turns
deterministic mode off.

- `mac.json`, `jetson.json`: only `deterministic_config`, the job-length estimates in scans. `jetson.json` equals the
  module defaults. Recordings with `"timings": ["mac", "jetson"]` run twice; a non-mac timing runs in `<map>_jetson/`.
- Refit them by running the recordings deterministic on that machine with the file being refit (`--timing <file>`;
  a fast-mode run's job mix differs), then `python fit_timing.py <out> <file> <new file>`. Rule, per LET: the
  smallest scale on the coefficients under which the fit runs' jobs overshoot at most once per run (each job's
  measured / estimated scans, `a.json` `job_ratios`), so a run expects at most one overshoot per LET. A replay waits
  for an overshot job (same graph); live, that one job lands late. A longer hold idles its worker on every job, and
  fewer matches are verified. The largest ratio has no fixed target (its rate is 1 / (jobs + 1), set by one job).
  The fast match's look-alike count is its own LET: its shape (scans per candidate scored, per same-place check) is a
  least-squares fit on the runs' counts, then the same rule. It prints a leave-one-recording-out overshoot check.
- An older rev may not know every field (`deterministic_config` rejects unknown ones): give the base its own file
  with `--base-timing` (`mac=FILE,jetson=FILE` keeps each recording's timings).

## Data

`--db NAME=PATH` uses a local db. Otherwise the recording's `cloud` upload is pulled once into `--data-dir`
(default `$GSC_BENCHMARK_DATA`, else the dimos cache dir) with `CloudData().pull`, after a one-time `dimos login`.
`hotel` and `huge_realsense` (whose GT stream is not in its cloud copy) run only with `--db`.

GT is each recording's first `gt` spec that resolves (see `score.py`); Point-LIO corrected where the recording has it.
