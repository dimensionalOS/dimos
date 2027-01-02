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

//! Cache of every cloud computation a closure search makes, keyed by (source, target, what), so a replay needs no clouds.

use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use crate::closure_check::alignment_memo::AlignmentCache;

/// Whether the cache stores what is computed or answers from what was.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Record,
    Replay,
}

pub struct IcpCache {
    pub mode: Mode,
    entries: Mutex<HashMap<String, Vec<f64>>>,
    pub hits: AtomicUsize,
    pub misses: AtomicUsize,
}

impl IcpCache {
    pub fn new(mode: Mode, entries: HashMap<String, Vec<f64>>) -> IcpCache {
        IcpCache {
            mode,
            entries: Mutex::new(entries),
            hits: AtomicUsize::new(0),
            misses: AtomicUsize::new(0),
        }
    }

    /// The cached value for `key`, else `compute()` (stored when recording, counted as a miss when replaying).
    pub fn get_or(&self, key: String, compute: impl FnOnce() -> Vec<f64>) -> Vec<f64> {
        if self.mode == Mode::Replay {
            if let Some(value) = self.entries.lock().unwrap().get(&key) {
                self.hits.fetch_add(1, Ordering::Relaxed);
                return value.clone();
            }
            self.misses.fetch_add(1, Ordering::Relaxed);
        }
        let value = compute();
        if self.mode == Mode::Record {
            self.entries.lock().unwrap().insert(key, value.clone());
        }
        value
    }

    /// Every entry, for writing out.
    pub fn entries(&self) -> HashMap<String, Vec<f64>> {
        self.entries.lock().unwrap().clone()
    }
}

/// Exact binary form (keeps NaN/inf): per entry, u32 key length + key bytes, u32 value count + f64s, little-endian.
pub fn to_bytes(entries: &HashMap<String, Vec<f64>>) -> Vec<u8> {
    let mut keys: Vec<&String> = entries.keys().collect();
    keys.sort();
    let mut out = Vec::new();
    for key in keys {
        out.extend((key.len() as u32).to_le_bytes());
        out.extend(key.as_bytes());
        let value = &entries[key];
        out.extend((value.len() as u32).to_le_bytes());
        for number in value {
            out.extend(number.to_le_bytes());
        }
    }
    out
}

pub fn from_bytes(bytes: &[u8]) -> Result<HashMap<String, Vec<f64>>, String> {
    let mut entries = HashMap::new();
    let mut at = 0;
    let take = |at: &mut usize, length: usize| -> Result<&[u8], String> {
        let slice = bytes
            .get(*at..*at + length)
            .ok_or_else(|| format!("icp cache truncated at byte {at}"))?;
        *at += length;
        Ok(slice)
    };
    const U32_BYTES: usize = std::mem::size_of::<u32>();
    const F64_BYTES: usize = std::mem::size_of::<f64>();
    let u32_at = |slice: &[u8]| u32::from_le_bytes(slice.try_into().unwrap()) as usize;
    while at < bytes.len() {
        let key_len = u32_at(take(&mut at, U32_BYTES)?);
        let key = String::from_utf8(take(&mut at, key_len)?.to_vec())
            .map_err(|error| error.to_string())?;
        let count = u32_at(take(&mut at, U32_BYTES)?);
        let value = take(&mut at, F64_BYTES * count)?
            .as_chunks::<F64_BYTES>()
            .0
            .iter()
            .map(|chunk| f64::from_le_bytes(*chunk))
            .collect();
        entries.insert(key, value);
    }
    Ok(entries)
}

impl AlignmentCache for IcpCache {
    fn get_or(&self, key: String, compute: &mut dyn FnMut() -> Vec<f64>) -> Vec<f64> {
        IcpCache::get_or(self, key, compute)
    }
    fn records(&self) -> bool {
        self.mode == Mode::Record
    }
}
