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
//! `<kf>` is `pgo-eval --keyframe-clouds`'s file and `--config` defaults to the `<kf>.json` it writes beside it (`index::Config`
//! derived from that run's GSC config). Every keyframe is added in order and queried as it arrives, as the module does,
//! its look-alike walk as deep as the pressure GSC had then asks (`index::look_alike_cap`); the
//! output is a candidate file (`closure_candidate::write_candidates`) whose `ts` is each query's keyframe time.
//!
//! `--premap-keyframes <kf> --premap-name <name>`: a prior map's keyframes (the same file format, body frame, as
//! `pgo-eval --premap` writes them) indexed apart; each keyframe's best match there follows its own candidates as one
//! cross-map candidate (`match_map` = the name).

use std::path::PathBuf;

use dimos_scan_context::closure_candidate::{candidates_of, premap_candidates, write_candidates};
use dimos_scan_context::index::{look_alike_cap, Config, PremapIndex, ScanContextIndex};
use dimos_scan_context::keyframe_clouds::read_keyframes;
use rayon::prelude::*;

fn run() -> Result<(), String> {
    let (mut keyframes, mut config, mut output) = (None, None, None);
    let (mut premap_keyframes, mut premap_name) = (None, String::new());
    let mut args = std::env::args().skip(1);
    while let Some(flag) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{flag} needs a value"));
        match flag.as_str() {
            "--keyframes" => keyframes = Some(PathBuf::from(value()?)),
            "--config" => config = Some(PathBuf::from(value()?)),
            "--output" => output = Some(PathBuf::from(value()?)),
            "--premap-keyframes" => premap_keyframes = Some(PathBuf::from(value()?)),
            "--premap-name" => premap_name = value()?,
            other => return Err(format!("unknown flag {other}")),
        }
    }
    let keyframes: PathBuf = keyframes.ok_or("--keyframes is required")?;
    let output: PathBuf = output.ok_or("--output is required")?;
    let config_path = config.unwrap_or_else(|| {
        let mut path = keyframes.clone().into_os_string();
        path.push(".json");
        path.into()
    });
    let config: Config = serde_json::from_str(
        &std::fs::read_to_string(&config_path).map_err(|e| format!("read {config_path:?}: {e}"))?,
    )
    .map_err(|e| format!("parse {config_path:?}: {e}"))?;
    let records = read_keyframes(
        &mut std::fs::File::open(&keyframes).map_err(|e| format!("open {keyframes:?}: {e}"))?,
    )
    .map_err(|e| format!("read {keyframes:?}: {e}"))?;
    let premap = match &premap_keyframes {
        Some(path) => {
            if premap_name.is_empty() {
                return Err("--premap-keyframes needs --premap-name".into());
            }
            let records = read_keyframes(
                &mut std::fs::File::open(path).map_err(|e| format!("open {path:?}: {e}"))?,
            )
            .map_err(|e| format!("read {path:?}: {e}"))?;
            // descriptors compare only at one ring range: the premap's, which GSC's config took when it loaded the premap
            if config.max_range_m <= 0.0 {
                return Err("--premap-keyframes needs the config's max_range_m set (the premap's ring range)".into());
            }
            let mut premap = PremapIndex::new(&premap_name, config);
            for record in &records {
                premap.add_keyframe(record.time, record.cloud.as_deref());
            }
            Some(premap)
        }
        None => None,
    };
    let started = std::time::Instant::now();
    let mut index = ScanContextIndex::new(config);
    for record in &records {
        index.add_keyframe(record.cloud.as_deref());
    }
    let indexed_s = started.elapsed().as_secs_f64();
    // each keyframe answered as the module answers it on arrival (a query reads only older keyframes), all at once
    let times = |k: usize| records[k].time;
    let answers: Vec<Vec<_>> = (0..records.len())
        .into_par_iter()
        .map(|k| {
            // as deep as GSC's pressure when it made this keyframe asks (what the module heard on `pressure` then)
            let depth = look_alike_cap(config.candidate_top_k, records[k].pressure as f64);
            // the prior map's answer (its proposal and look-alike walk), after the query's own candidates
            let cross_map = premap
                .as_ref()
                .and_then(|premap| {
                    let answer = index.query_premap_walk(k, premap)?;
                    Some(premap_candidates(
                        &answer,
                        &answer.walk.matches(depth),
                        depth,
                        records[k].time,
                        |p| premap.time(p),
                        premap.name(),
                        config.n_sectors,
                        "scan_context",
                        records[k].time,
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
                config.n_sectors,
                "scan_context",
                records[k].time,
            );
            candidates.extend(cross_map);
            candidates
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
