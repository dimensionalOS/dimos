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

//! The M20's USD as a HardwareModule provides it: hardware.usda (assets/m20.usda) and the meshes it references, read from the assets folder.

use std::path::{Path, PathBuf};

/// hardware.usda, the name a HardwareModule provides its USD under
pub const HARDWARE_USD: &str = "hardware.usda";

/// dimos.msgs.files.File: a uri and its whole data (empty for a uri not provided)
pub struct File {
    pub uri: String,
    pub data: Vec<u8>,
    pub ts: f64,
}

/// File's wire format: f64 ts and u32 uri length (little-endian), the uri, then the data.
pub fn encode(file: &File) -> Vec<u8> {
    let mut out = Vec::with_capacity(12 + file.uri.len() + file.data.len());
    out.extend_from_slice(&file.ts.to_le_bytes());
    out.extend_from_slice(&(file.uri.len() as u32).to_le_bytes());
    out.extend_from_slice(file.uri.as_bytes());
    out.extend_from_slice(&file.data);
    out
}

const MESHES: &[&str] = &[
    "base_link",
    "fl_hipx",
    "fl_hipy",
    "fl_knee",
    "fl_wheel",
    "fr_hipx",
    "fr_hipy",
    "fr_knee",
    "fr_wheel",
    "hl_hipx",
    "hl_hipy",
    "hl_knee",
    "hl_wheel",
    "hr_hipx",
    "hr_hipy",
    "hr_knee",
    "hr_wheel",
];

/// The first bytes of a Git LFS pointer file.
const LFS_POINTER: &[u8] = b"version https://git-lfs";

/// The file in `assets_dir` (the M20's assets folder) that `uri` names, None for a uri not provided.
fn path_of(assets_dir: &Path, uri: &str) -> Option<PathBuf> {
    if uri == HARDWARE_USD {
        return Some(assets_dir.join("m20.usda"));
    }
    let mesh = uri.strip_prefix("meshes/")?.strip_suffix(".usdc")?;
    MESHES.contains(&mesh).then(|| assets_dir.join(uri))
}

/// A viewer's render_file_request: any .usd / .usda name gets hardware.usda, a file it references that file, else None.
pub fn render_reply(assets_dir: &Path, uri: &str, ts: f64) -> Option<File> {
    let usd = uri.ends_with(".usd") || uri.ends_with(".usda");
    let path = if usd { HARDWARE_USD } else { uri };
    path_of(assets_dir, path)?;
    Some(File {
        uri: uri.to_string(),
        ..reply(assets_dir, path, ts)
    })
}

/// The whole file asked for by `uri` from `assets_dir`, empty for one not provided or unreadable.
pub fn reply(assets_dir: &Path, uri: &str, ts: f64) -> File {
    let data = path_of(assets_dir, uri).map_or_else(Vec::new, |path| {
        match std::fs::read(&path) {
            // a checkout that skipped Git LFS holds ~130-byte pointers: serving one would fail every viewer's mesh load
            Ok(data) if data.starts_with(LFS_POINTER) => {
                tracing::error!(path = %path.display(), "a hardware file is a Git LFS pointer, not served; run `git lfs pull` in this checkout");
                Vec::new()
            }
            Ok(data) => data,
            Err(error) => {
                tracing::warn!(%error, path = %path.display(), "cannot read a hardware file");
                Vec::new()
            }
        }
    });
    File {
        uri: uri.to_string(),
        data,
        ts,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The assets folder when it holds real meshes: a checkout without Git LFS has pointers, which are not served.
    fn pulled_assets() -> Option<PathBuf> {
        let assets = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../python/dimos/robot/deeprobotics/m20/assets");
        let mesh = std::fs::read(assets.join("meshes/base_link.usdc")).ok()?;
        (!mesh.starts_with(LFS_POINTER)).then_some(assets)
    }

    #[test]
    fn a_git_lfs_pointer_is_not_served_as_a_mesh() {
        let dir = std::env::temp_dir().join(format!("m20_lfs_pointer_{}", std::process::id()));
        std::fs::create_dir_all(dir.join("meshes")).unwrap();
        let pointer = b"version https://git-lfs.github.com/spec/v1\noid sha256:00\nsize 1\n";
        std::fs::write(dir.join("meshes/fl_knee.usdc"), pointer).unwrap();
        assert!(reply(&dir, "meshes/fl_knee.usdc", 0.0).data.is_empty());
        std::fs::write(dir.join("meshes/fl_knee.usdc"), b"PXR-USDC").unwrap();
        assert_eq!(reply(&dir, "meshes/fl_knee.usdc", 0.0).data, b"PXR-USDC");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn every_mesh_hardware_usda_references_is_provided() {
        let Some(assets) = pulled_assets() else {
            return;
        };
        let usd = String::from_utf8(reply(&assets, HARDWARE_USD, 0.0).data).unwrap();
        let referenced: Vec<&str> = usd.split('@').skip(1).step_by(2).collect();
        assert_eq!(referenced.len(), 17);
        for uri in referenced {
            assert!(
                !reply(&assets, uri, 0.0).data.is_empty(),
                "{uri} not provided"
            );
        }
        assert!(reply(&assets, "meshes/nope.usdc", 0.0).data.is_empty());
    }

    #[test]
    fn a_render_request_gets_the_usd_its_meshes_and_nothing_else() {
        let Some(assets) = pulled_assets() else {
            return;
        };
        let usd = render_reply(&assets, "*.usd", 0.0).unwrap();
        assert_eq!(usd.uri, "*.usd");
        assert!(usd.data.starts_with(b"#usda"));
        assert!(!render_reply(&assets, "meshes/fl_knee.usdc", 0.0)
            .unwrap()
            .data
            .is_empty());
        assert!(render_reply(&assets, "*.urdf", 0.0).is_none());
        assert!(render_reply(&assets, "/etc/passwd", 0.0).is_none());
    }

    #[test]
    fn a_file_encodes_as_dimos_files_file() {
        let bytes = encode(&File {
            uri: "a".into(),
            data: b"xy".to_vec(),
            ts: 1.5,
        });
        assert_eq!(
            bytes,
            [&1.5f64.to_le_bytes()[..], &1u32.to_le_bytes(), b"a", b"xy"].concat()
        );
    }
}
