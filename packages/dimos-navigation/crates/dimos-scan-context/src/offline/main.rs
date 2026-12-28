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

//! `scan-context-offline`: the module over a pgo-eval keyframe dump (`--keyframes`), in lockstep with pgo-eval (`--stream`), or with a premap index (`--premap-keyframes`); candidates out as `closure_candidate::write_candidates` records.

use std::io::Write;
use std::path::PathBuf;

use dimos_scan_context::closure_candidate::{
    candidates_of, premap_candidates, write_candidates, ClosureCandidate, PREMAP,
};
use dimos_scan_context::index::{look_alike_cap, Config, PremapIndex, ScanContextIndex};
use dimos_scan_context::keyframe_clouds::{read_keyframe, read_keyframes};
use rayon::prelude::*;

/// Keyframe `keyframe`'s answer as the module sends it, its walk `depth` deep: its own candidates, then the premap's.
fn answer(
    index: &ScanContextIndex,
    premap: Option<&PremapIndex>,
    keyframe: usize,
    depth: usize,
    times: impl Fn(usize) -> f64,
) -> Vec<ClosureCandidate> {
    let (time, n_sectors) = (times(keyframe), index.config().n_sectors);
    let cross_map = premap
        .and_then(|premap| {
            let answer = index.query_premap_walk(keyframe, premap)?;
            Some(premap_candidates(
                &answer,
                &answer.walk.matches(depth),
                depth,
                time,
                |premap_keyframe| premap.time(premap_keyframe),
                premap.name(),
                n_sectors,
                "scan_context",
                time,
            ))
        })
        .unwrap_or_default();
    let Some(answer) = index.query_at(keyframe) else {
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
            // a `pgo-eval --keyframe-clouds` file; each keyframe is added in order and queried as it arrives
            "--keyframes" => keyframes = Some(PathBuf::from(value()?)),
            // `index::Config`'s GSC-side fields (default: the `<kf>.json` beside --keyframes)
            "--config" => config = Some(PathBuf::from(value()?)),
            "--output" => output = Some(PathBuf::from(value()?)),
            // a premap's keyframes indexed apart; each keyframe's best match there follows as a cross-map candidate
            "--premap-keyframes" => premap_keyframes = Some(PathBuf::from(value()?)),
            // lockstep with `pgo-eval --scan-context`: keyframe records on stdin, each one's candidates then a zero length on stdout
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
        &std::fs::read_to_string(&config_path)
            .map_err(|error| format!("read {config_path:?}: {error}"))?,
    )
    .map_err(|error| format!("parse {config_path:?}: {error}"))?;
    let premap = match &premap_keyframes {
        Some(path) => {
            let records = read_keyframes(
                &mut std::fs::File::open(path)
                    .map_err(|error| format!("open {path:?}: {error}"))?,
            )
            .map_err(|error| format!("read {path:?}: {error}"))?;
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
            read_keyframe(&mut input).map_err(|error| format!("read stdin: {error}"))?
        {
            index.add_keyframe(record.cloud.as_deref());
            times.push(record.time);
            let depth = look_alike_cap(config.candidate_top_k, record.pressure as f64);
            let candidates = answer(
                &index,
                premap.as_ref(),
                times.len() - 1,
                depth,
                |keyframe| times[keyframe],
            );
            write_candidates(&mut out, &candidates)
                .and_then(|_| out.write_all(&0u32.to_le_bytes()))
                .and_then(|_| out.flush())
                .map_err(|error| format!("write stdout: {error}"))?;
        }
        return Ok(());
    }
    let keyframes: PathBuf = keyframes.ok_or("--keyframes is required")?;
    let output: PathBuf = output.ok_or("--output is required")?;
    let records = read_keyframes(
        &mut std::fs::File::open(&keyframes)
            .map_err(|error| format!("open {keyframes:?}: {error}"))?,
    )
    .map_err(|error| format!("read {keyframes:?}: {error}"))?;
    let started = std::time::Instant::now();
    for record in &records {
        index.add_keyframe(record.cloud.as_deref());
    }
    let indexed_s = started.elapsed().as_secs_f64();
    // each keyframe answered as the module answers it on arrival (a query reads only older keyframes), all at once
    let answers: Vec<Vec<_>> = (0..records.len())
        .into_par_iter()
        .map(|keyframe| {
            // as deep as GSC's pressure when it made this keyframe asks (what the module heard on `pressure` then)
            let depth = look_alike_cap(config.candidate_top_k, records[keyframe].pressure as f64);
            answer(&index, premap.as_ref(), keyframe, depth, |keyframe| {
                records[keyframe].time
            })
        })
        .collect();
    let candidates: Vec<_> = answers.into_iter().flatten().collect();
    let answered_s = started.elapsed().as_secs_f64() - indexed_s;
    let mut file = std::io::BufWriter::new(
        std::fs::File::create(&output).map_err(|error| format!("create {output:?}: {error}"))?,
    );
    write_candidates(&mut file, &candidates)
        .map_err(|error| format!("write {output:?}: {error}"))?;
    eprintln!(
        "scan-context-offline: {} keyframes -> {} candidates in {:.2}s (index {indexed_s:.2}s, queries {answered_s:.2}s) -> {output:?}",
        records.len(),
        candidates.len(),
        started.elapsed().as_secs_f64()
    );
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("scan-context-offline: {error}");
        std::process::exit(1);
    }
}
