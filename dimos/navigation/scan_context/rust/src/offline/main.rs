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

//! `scan-context-offline --keyframes <kf> [--config <json>] --output <candidates>`: the module's answers over a pgo-eval keyframe dump.
//!
//! `<kf>` is `pgo-eval --keyframe-clouds`'s file and `--config` defaults to the `<kf>.json` it writes beside it (`index::Config`'s
//! GSC-side fields; the rest take the module's defaults). Every keyframe is added in order and queried as it arrives, as the
//! module does, its look-alike walk as deep as the pressure GSC had then asks (`index::look_alike_cap`); the output is a
//! candidate file (`closure_candidate::write_candidates`) whose `ts` is each query's keyframe time.
//!
//! `--stream --config <json>`: the module in lockstep with a pgo-eval run (`pgo-eval --scan-context`): keyframe records
//! in on stdin, each one's candidates out on stdout as it arrives (a candidate file's records, then a zero length).
//!
//! `--premap-keyframes <kf>`: a prior map's keyframes (the same file format, body frame, as `pgo-eval --premap` writes them)
//! indexed apart (`PremapIndex::from_keyframes`, whose ring range the live keyframes then share); each keyframe's best
//! match there follows its own candidates as cross-map candidates (`match_map` = `PREMAP`).

use std::io::Write;
use std::path::PathBuf;

use dimos_scan_context::closure_candidate::{
    candidates_of, premap_candidates, write_candidates, ClosureCandidate, PREMAP,
};
use dimos_scan_context::index::{look_alike_cap, Config, PremapIndex, ScanContextIndex};
use dimos_scan_context::keyframe_clouds::{read_keyframe, read_keyframes};
use rayon::prelude::*;

/// Keyframe `k`'s answer as the module sends it, its walk `depth` deep: its own candidates, then the premap's.
fn answer(
    index: &ScanContextIndex,
    premap: Option<&PremapIndex>,
    k: usize,
    depth: usize,
    times: impl Fn(usize) -> f64,
) -> Vec<ClosureCandidate> {
    let (time, n_sectors) = (times(k), index.config().n_sectors);
    let cross_map = premap
        .and_then(|premap| {
            let answer = index.query_premap_walk(k, premap)?;
            Some(premap_candidates(
                &answer,
                &answer.walk.matches(depth),
                depth,
                time,
                |p| premap.time(p),
                premap.name(),
                n_sectors,
                "scan_context",
                time,
            ))
        })
        .unwrap_or_default();
    let Some(answer) = index.query_at(k) else {
        return cross_map;
    };
    let matches = answer.walk.matches(depth);
    let mut candidates = candidates_of(
        &answer,
        &matches,
        depth,
        times,
        n_sectors,
        "scan_context",
        time,
    );
    candidates.extend(cross_map);
    candidates
}

fn run() -> Result<(), String> {
    let (mut keyframes, mut config, mut output) = (None, None, None);
    let (mut premap_keyframes, mut stream) = (None, false);
    let mut args = std::env::args().skip(1);
    while let Some(flag) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{flag} needs a value"));
        match flag.as_str() {
            "--keyframes" => keyframes = Some(PathBuf::from(value()?)),
            "--config" => config = Some(PathBuf::from(value()?)),
            "--output" => output = Some(PathBuf::from(value()?)),
            "--premap-keyframes" => premap_keyframes = Some(PathBuf::from(value()?)),
            "--stream" => stream = true,
            other => return Err(format!("unknown flag {other}")),
        }
    }
    let config_path = match (&config, &keyframes) {
        (Some(path), _) => path.clone(),
        (None, Some(keyframes)) => {
            let mut path = keyframes.clone().into_os_string();
            path.push(".json");
            path.into()
        }
        (None, None) => return Err("--config (or --keyframes) is required".into()),
    };
    let mut config: Config = serde_json::from_str(
        &std::fs::read_to_string(&config_path).map_err(|e| format!("read {config_path:?}: {e}"))?,
    )
    .map_err(|e| format!("parse {config_path:?}: {e}"))?;
    let premap = match &premap_keyframes {
        Some(path) => {
            let records = read_keyframes(
                &mut std::fs::File::open(path).map_err(|e| format!("open {path:?}: {e}"))?,
            )
            .map_err(|e| format!("read {path:?}: {e}"))?;
            let keyframes: Vec<(f64, Option<&[[f32; 3]]>)> = records
                .iter()
                .map(|record| (record.time, record.cloud.as_deref()))
                .collect();
            let premap = PremapIndex::from_keyframes(PREMAP, config, &keyframes);
            // descriptors compare only at one ring range: the premap's
            config.max_range_m = premap.config().max_range_m;
            Some(premap)
        }
        None => None,
    };
    let mut index = ScanContextIndex::new(config);
    if stream {
        // each keyframe answered on arrival, as deep as the pressure GSC had when it made it asks
        let (mut input, mut out) = (std::io::stdin().lock(), std::io::stdout().lock());
        let mut times = Vec::new();
        while let Some(record) =
            read_keyframe(&mut input).map_err(|e| format!("read stdin: {e}"))?
        {
            index.add_keyframe(record.cloud.as_deref());
            times.push(record.time);
            let depth = look_alike_cap(config.candidate_top_k, record.pressure as f64);
            let candidates = answer(&index, premap.as_ref(), times.len() - 1, depth, |k| {
                times[k]
            });
            write_candidates(&mut out, &candidates)
                .and_then(|_| out.write_all(&0u32.to_le_bytes()))
                .and_then(|_| out.flush())
                .map_err(|e| format!("write stdout: {e}"))?;
        }
        return Ok(());
    }
    let keyframes: PathBuf = keyframes.ok_or("--keyframes is required")?;
    let output: PathBuf = output.ok_or("--output is required")?;
    let records = read_keyframes(
        &mut std::fs::File::open(&keyframes).map_err(|e| format!("open {keyframes:?}: {e}"))?,
    )
    .map_err(|e| format!("read {keyframes:?}: {e}"))?;
    let started = std::time::Instant::now();
    for record in &records {
        index.add_keyframe(record.cloud.as_deref());
    }
    let indexed_s = started.elapsed().as_secs_f64();
    // each keyframe answered as the module answers it on arrival (a query reads only older keyframes), all at once
    let answers: Vec<Vec<_>> = (0..records.len())
        .into_par_iter()
        .map(|k| {
            // as deep as GSC's pressure when it made this keyframe asks (what the module heard on `pressure` then)
            let depth = look_alike_cap(config.candidate_top_k, records[k].pressure as f64);
            answer(&index, premap.as_ref(), k, depth, |k| records[k].time)
        })
        .collect();
    let candidates: Vec<_> = answers.into_iter().flatten().collect();
    let answered_s = started.elapsed().as_secs_f64() - indexed_s;
    let mut file = std::io::BufWriter::new(
        std::fs::File::create(&output).map_err(|e| format!("create {output:?}: {e}"))?,
    );
    write_candidates(&mut file, &candidates).map_err(|e| format!("write {output:?}: {e}"))?;
    eprintln!(
        "scan-context-offline: {} keyframes -> {} candidates in {:.2}s (index {indexed_s:.2}s, queries {answered_s:.2}s) -> {output:?}",
        records.len(),
        candidates.len(),
        started.elapsed().as_secs_f64()
    );
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("scan-context-offline: {e}");
        std::process::exit(1);
    }
}
