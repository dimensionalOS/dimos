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

//! `files.FileInfo` (dimos/msgs/files/FileInfo.py): a file named by its uri, with its sha256 and
//! mtime when known, and its bytes unless it is only a header. Same byte layout as the Python one.

use std::io;

const HAS_SHA256: u8 = 1;
const HAS_MTIME: u8 = 2;
const HAS_CONTENT: u8 = 4;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct FileInfo {
    pub ts: f64,
    pub uri: String,
    /// "sha256:<64 hex>".
    pub sha256: Option<String>,
    pub mtime: Option<f64>,
    /// None is a header only.
    pub content: Option<Vec<u8>>,
}

impl FileInfo {
    /// A request for `uri` from one already holding the file with sha256 `held`.
    pub fn request(uri: &str, held: Option<&str>) -> Self {
        Self {
            ts: now_secs(),
            uri: uri.to_string(),
            sha256: held.map(str::to_string),
            ..Self::default()
        }
    }

    pub fn encode(&self) -> Vec<u8> {
        let flags = if self.sha256.is_some() { HAS_SHA256 } else { 0 }
            | if self.mtime.is_some() { HAS_MTIME } else { 0 }
            | if self.content.is_some() {
                HAS_CONTENT
            } else {
                0
            };
        let mut out =
            Vec::with_capacity(32 + self.uri.len() + self.content.as_ref().map_or(0, Vec::len));
        out.extend_from_slice(&self.ts.to_le_bytes());
        out.push(flags);
        out.extend_from_slice(&(self.uri.len() as u32).to_le_bytes());
        out.extend_from_slice(self.uri.as_bytes());
        if let Some(sha256) = &self.sha256 {
            out.extend_from_slice(&(sha256.len() as u16).to_le_bytes());
            out.extend_from_slice(sha256.as_bytes());
        }
        if let Some(mtime) = self.mtime {
            out.extend_from_slice(&mtime.to_le_bytes());
        }
        if let Some(content) = &self.content {
            out.extend_from_slice(content);
        }
        out
    }

    pub fn decode(data: &[u8]) -> io::Result<Self> {
        let mut at = 0;
        let mut take = |n: usize| -> io::Result<&[u8]> {
            let bytes = data.get(at..at + n).ok_or_else(|| {
                io::Error::new(io::ErrorKind::UnexpectedEof, "FileInfo is truncated")
            })?;
            at += n;
            Ok(bytes)
        };
        let ts = f64::from_le_bytes(take(8)?.try_into().unwrap());
        let flags = take(1)?[0];
        let uri_length = u32::from_le_bytes(take(4)?.try_into().unwrap()) as usize;
        let uri = utf8(take(uri_length)?)?;
        let sha256 = if flags & HAS_SHA256 != 0 {
            let length = u16::from_le_bytes(take(2)?.try_into().unwrap()) as usize;
            Some(utf8(take(length)?)?)
        } else {
            None
        };
        let mtime = if flags & HAS_MTIME != 0 {
            Some(f64::from_le_bytes(take(8)?.try_into().unwrap()))
        } else {
            None
        };
        let content = (flags & HAS_CONTENT != 0).then(|| data[at..].to_vec());
        Ok(Self {
            ts,
            uri,
            sha256,
            mtime,
            content,
        })
    }
}

/// The wall clock in seconds.
pub fn now_secs() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

fn utf8(bytes: &[u8]) -> io::Result<String> {
    String::from_utf8(bytes.to_vec()).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_and_matches_the_python_layout() {
        let full = FileInfo {
            ts: 1.5,
            uri: "meshes/a.usdc".into(),
            sha256: Some("sha256:ab".into()),
            mtime: Some(2.0),
            content: Some(b"xyz".to_vec()),
        };
        assert_eq!(FileInfo::decode(&full.encode()).unwrap(), full);
        // FileInfo("hardware.usda", ts=1.5).lcm_encode() in Python.
        let header = FileInfo {
            ts: 1.5,
            uri: "hardware.usda".into(),
            ..FileInfo::default()
        };
        let mut python = 1.5f64.to_le_bytes().to_vec();
        python.push(0);
        python.extend_from_slice(&13u32.to_le_bytes());
        python.extend_from_slice(b"hardware.usda");
        assert_eq!(header.encode(), python);
        assert!(FileInfo::decode(&python[..10]).is_err());
    }
}
