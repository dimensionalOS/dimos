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

//! The USD test fixtures, kept in Git LFS as data/.lfs/dimos_module_usd_fixtures.tar.gz (as Python's get_data unpacks them).

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

const NAME: &str = "dimos_module_usd_fixtures";

fn run(command: &mut Command) {
    let status = command
        .status()
        .unwrap_or_else(|e| panic!("{command:?}: {e}"));
    assert!(status.success(), "{command:?} failed: {status}");
}

/// The unpacked fixtures folder: $DIMOS_MODULE_FIXTURES (the nix test run sets it), else data/<NAME>, pulled and unpacked once.
pub fn fixtures() -> PathBuf {
    static DIR: OnceLock<PathBuf> = OnceLock::new();
    DIR.get_or_init(unpack).clone()
}

fn unpack() -> PathBuf {
    if let Some(dir) = std::env::var_os("DIMOS_MODULE_FIXTURES") {
        return dir.into();
    }
    // Read when the test runs, as cargo sets it, since the build's own checkout may be gone by then.
    let crate_dir =
        std::env::var_os("CARGO_MANIFEST_DIR").expect("the test runner sets CARGO_MANIFEST_DIR");
    // canonical, as the goldens compare file paths
    let data = Path::new(&crate_dir)
        .join("../../../data")
        .canonicalize()
        .expect("the repo's data folder");
    let unpacked = data.join(NAME);
    if unpacked.is_dir() {
        return unpacked;
    }
    let archive = format!("data/.lfs/{NAME}.tar.gz");
    run(Command::new("git")
        .args(["lfs", "pull", "--include", &archive, "--exclude="])
        .current_dir(data.join("..")));
    // unpacked beside, then renamed in: a test running at the same time sees all of it or none
    let staging = data.join(format!(".{NAME}.{}", std::process::id()));
    std::fs::create_dir_all(&staging).expect("making the staging folder");
    run(Command::new("tar")
        .arg("-xzf")
        .arg(data.join(format!(".lfs/{NAME}.tar.gz")))
        .arg("-C")
        .arg(&staging));
    // another test may have renamed its copy in first
    let _ = std::fs::rename(staging.join(NAME), &unpacked);
    let _ = std::fs::remove_dir_all(&staging);
    unpacked
}
