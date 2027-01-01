// Copyright 2026-2027 Dimensional Inc.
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

//! The USD test fixtures, an archive in the data bucket (as Python's get_data fetches and unpacks it).

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

const NAME: &str = "dimos_module_usd_fixtures";
/// The archive's name in the bucket and in the store, as in Python's get_data("<HASH>/<NAME>"): the first 32 digits of its SHA-256.
const HASH: &str = "0ed7b0e1aa3a0d37f5f3379b3279dafc";
const BUCKET: &str = "https://dimos-data.s3.us-east-2.amazonaws.com";

fn run(command: &mut Command) {
    let status = command
        .status()
        .unwrap_or_else(|e| panic!("{command:?}: {e}"));
    assert!(status.success(), "{command:?} failed: {status}");
}

/// A file's SHA-256, from sha256sum, or from shasum where there is none (macOS).
fn sha256(file: &Path) -> String {
    let output = Command::new("sha256sum")
        .arg(file)
        .output()
        .or_else(|_| {
            Command::new("shasum")
                .args(["-a", "256"])
                .arg(file)
                .output()
        })
        .expect("sha256sum or shasum");
    assert!(output.status.success(), "hashing {file:?} failed");
    let line = String::from_utf8_lossy(&output.stdout);
    line.split_whitespace()
        .next()
        .unwrap_or_default()
        .to_string()
}

/// The unpacked fixtures folder: $DIMOS_MODULE_FIXTURES (the nix test run sets it), else <store>/<HASH>/<NAME>, fetched and unpacked once.
pub fn fixtures() -> PathBuf {
    static DIR: OnceLock<PathBuf> = OnceLock::new();
    DIR.get_or_init(unpack).clone()
}

/// Keep test extractions separate from Python's read-only dataset store.
fn store() -> PathBuf {
    let cache = match std::env::var_os("XDG_CACHE_HOME") {
        Some(dir) => PathBuf::from(dir),
        None => PathBuf::from(std::env::var_os("HOME").expect("HOME")).join(".cache"),
    };
    cache.join("dimos/rust-test-fixtures")
}

fn unpack() -> PathBuf {
    if let Some(dir) = std::env::var_os("DIMOS_MODULE_FIXTURES") {
        return dir.into();
    }
    let store = store();
    std::fs::create_dir_all(&store).expect("making the data store");
    // canonical, as the goldens compare file paths
    let store = store.canonicalize().expect("the data store");
    let unpacked = store.join(HASH);
    if !unpacked.is_dir() {
        // fetched and unpacked beside, then renamed in: a test running at the same time sees all of it or none
        let staging = store.join(format!(".{HASH}.{}", std::process::id()));
        std::fs::create_dir_all(staging.join("unpacked")).expect("making the staging folder");
        let archive = staging.join("archive.tar.gz");
        run(Command::new("curl")
            .args(["-sSfL", "-o"])
            .arg(&archive)
            .arg(format!("{BUCKET}/{HASH}.tar.gz")));
        let digest = sha256(&archive);
        assert!(
            digest.starts_with(HASH),
            "{BUCKET}/{HASH}.tar.gz has the SHA-256 {digest}, which is not its name"
        );
        run(Command::new("tar")
            .arg("-xzf")
            .arg(&archive)
            .arg("-C")
            .arg(staging.join("unpacked")));
        if let Err(error) = std::fs::rename(staging.join("unpacked"), &unpacked) {
            // Another test process may already have published the same archive.
            assert!(
                unpacked.join(NAME).is_dir(),
                "publishing {unpacked:?}: {error}"
            );
        }
        let _ = std::fs::remove_dir_all(&staging);
    }
    unpacked.join(NAME)
}
