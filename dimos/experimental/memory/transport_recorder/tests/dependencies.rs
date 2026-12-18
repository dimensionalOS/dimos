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

//! zenoh 1.10 pins lz4_flex 0.10, whose block decompression can read past what a peer sent
//! (RUSTSEC-2026-0041). zenoh decompresses only when built with `transport_compression`, so the
//! recorder, which takes traffic from any peer on the bus, must be built without it.

use std::process::Command;

#[test]
fn zenoh_is_built_without_transport_compression() {
    // Read at run time: a build without cargo, as nix's is, compiles this and skips it.
    let cargo = std::env::var("CARGO").unwrap_or_else(|_| "cargo".into());
    let metadata = Command::new(cargo)
        .args([
            "metadata",
            "--format-version",
            "1",
            "--offline",
            "--features",
            "zenoh",
        ])
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .unwrap();
    assert!(metadata.status.success(), "cargo metadata failed");
    let metadata: serde_json::Value = serde_json::from_slice(&metadata.stdout).unwrap();
    let packages = metadata["packages"].as_array().unwrap();
    let transport_ids: Vec<&str> = packages
        .iter()
        .filter(|package| package["name"] == "zenoh-transport")
        .map(|package| package["id"].as_str().unwrap())
        .collect();
    assert!(
        !transport_ids.is_empty(),
        "the recorder no longer builds zenoh-transport"
    );
    for node in metadata["resolve"]["nodes"].as_array().unwrap() {
        if transport_ids.contains(&node["id"].as_str().unwrap()) {
            let features = node["features"].as_array().unwrap();
            assert!(!features.contains(&"transport_compression".into()));
        }
    }
}
