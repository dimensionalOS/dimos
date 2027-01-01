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

//! The sha256 a prim declares for the files it names (usd_utils/assets.py).

use std::collections::BTreeMap;

use sha2::{Digest, Sha256};

use super::{error, Result};

const HASH_ALGORITHM: &str = "sha256";

/// `sha256:<hex>` of `data`, as a prim's assetInfo version names a file.
pub fn asset_hash(data: &[u8]) -> String {
    let digest = Sha256::digest(data);
    let hex: String = digest.iter().map(|byte| format!("{byte:02x}")).collect();
    format!("{HASH_ALGORITHM}:{hex}")
}

/// The assetInfo version of a prim naming these files (path -> `sha256:<hex>`): `sha256:` then each hex digest, ordered by path, joined by ':'.
pub fn files_version(file_hashes: &BTreeMap<String, String>) -> Result<String> {
    if file_hashes.is_empty() {
        return Err(error("a prim naming no files has no version to declare"));
    }
    let digests: Vec<&str> = file_hashes
        .values()
        .map(|hash| hash.split_once(':').map_or("", |(_, hex)| hex))
        .collect();
    Ok(format!("{HASH_ALGORITHM}:{}", digests.join(":")))
}
