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

#![cfg(feature = "native")]

use dimos_gsc_pgo::config::DeterministicConfig;

/// The module's deterministic job estimates default to the R1 Jetson timing file the benchmark runs with.
#[test]
fn deterministic_defaults_equal_jetson_timing_file() {
    let jetson_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../python/dimos/navigation/gsc_pgo/benchmark/jetson.json");
    if !jetson_path.exists() {
        eprintln!(
            "{} isn't in this source tree (a crate-only build); skipped",
            jetson_path.display()
        );
        return;
    }
    let jetson: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&jetson_path).unwrap()).unwrap();
    let jetson_config: DeterministicConfig =
        serde_json::from_value(jetson["deterministic_config"].clone()).unwrap();
    assert_eq!(
        serde_json::to_value(DeterministicConfig::default()).unwrap(),
        serde_json::to_value(jetson_config).unwrap()
    );
}
