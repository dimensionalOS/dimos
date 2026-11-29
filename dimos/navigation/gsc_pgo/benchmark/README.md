# GSC benchmark

Replays the recordings in `recordings.json` through `pgo-eval` and scores each run against ground truth.

```sh
# A/B: this working tree (built first) vs a git rev, every recording
python dimos/navigation/gsc_pgo/benchmark/benchmark.py run --build --base gsc_stable_0.0.6 --out runs/ab
# one recording, a given binary, Jetson timings, one setting changed
python dimos/navigation/gsc_pgo/benchmark/benchmark.py run --recordings small_l1 --binary path/to/pgo-eval \
    --timing jetson --config '{"closure_gnc_inlier_probability": 0.99}' --out runs/x
# rescore (writes runs/ab/scores.json and prints cand vs base per map)
python dimos/navigation/gsc_pgo/benchmark/benchmark.py score runs/ab
```

Output: `<out>/cand/<map>/` and `<out>/base/<map>/` (`config.json`, `a.json`, `a.kf`, `a.kf.closures`, `a.kf.edges`,
`solve.jsonl`, `a.log`, `run.log`, `summary.json`), and `<out>/scores.json` keyed `"<side>/<map>"`: GT error of the
final map and live (median, p95), raw odometry error, AprilTag spread (raw / final / live) where the recording has tags,
closures committed / kept, per-job overshoots, speed (x real time).

## Configs

Each run's config is `config.json` (`{"mode": "deterministic"}`: every job is held to its estimate, so the graph is
the same on any machine) | the timing file | `--config`. One config for every recording. `{"mode": "fast"}` turns
deterministic mode off.

- `mac.json`, `jetson.json`: only `deterministic_config`, the job-length estimates in scans. `jetson.json` equals the
  module defaults. Recordings with `"timings": ["mac", "jetson"]` run twice; a non-mac timing runs in `<map>_jetson/`.
- Refit them by running the recordings in fast mode on that machine (`--timing <file> --config '{"mode": "fast"}'`)
  and taking the max over maps of each field of `pgo-eval: suggested deterministic_config:` in each `run.log`.
- An older rev may not know every field (`deterministic_config` rejects unknown ones): give the base its own file
  with `--base-timing` (`mac=FILE,jetson=FILE` keeps each recording's timings).

## Data

`--db NAME=PATH` uses a local db. Otherwise the recording's `cloud` upload is pulled once into `--data-dir`
(default `$GSC_BENCHMARK_DATA`, else the dimos cache dir) with `CloudData().pull`, after a one-time `dimos login`.
`hotel` and `huge_realsense` (whose GT stream is not in its cloud copy) run only with `--db`.

GT is each recording's first `gt` spec that resolves (see `score.py`); Point-LIO corrected where the recording has it.
