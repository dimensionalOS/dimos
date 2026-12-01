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

//! The M20's USD as a HardwareModule provides it: hardware.usda (assets/m20.usda) and the meshes it references.

/// hardware.usda, the name a HardwareModule provides its USD under
pub const HARDWARE_USD: &str = "hardware.usda";

/// dimos.msgs.files.File: a uri and its whole data (empty for a uri not provided)
pub struct File {
    pub uri: String,
    pub data: &'static [u8],
    pub ts: f64,
}

/// File's wire format: f64 ts and u32 uri length (little-endian), the uri, then the data.
pub fn encode(file: &File) -> Vec<u8> {
    let mut out = Vec::with_capacity(12 + file.uri.len() + file.data.len());
    out.extend_from_slice(&file.ts.to_le_bytes());
    out.extend_from_slice(&(file.uri.len() as u32).to_le_bytes());
    out.extend_from_slice(file.uri.as_bytes());
    out.extend_from_slice(file.data);
    out
}

macro_rules! mesh {
    ($name:literal) => {
        (
            concat!("meshes/", $name, ".usdc"),
            include_bytes!(concat!("../../../assets/meshes/", $name, ".usdc")) as &[u8],
        )
    };
}

/// Every file provided, by the uri it is asked for (paths relative to hardware.usda, as it references them).
const FILES: &[(&str, &[u8])] = &[
    (HARDWARE_USD, include_bytes!("../../../assets/m20.usda")),
    mesh!("base_link"),
    mesh!("fl_hipx"),
    mesh!("fl_hipy"),
    mesh!("fl_knee"),
    mesh!("fl_wheel"),
    mesh!("fr_hipx"),
    mesh!("fr_hipy"),
    mesh!("fr_knee"),
    mesh!("fr_wheel"),
    mesh!("hl_hipx"),
    mesh!("hl_hipy"),
    mesh!("hl_knee"),
    mesh!("hl_wheel"),
    mesh!("hr_hipx"),
    mesh!("hr_hipy"),
    mesh!("hr_knee"),
    mesh!("hr_wheel"),
];

/// The whole file asked for by `uri`, empty for one not provided.
pub fn reply(uri: &str, ts: f64) -> File {
    let data = FILES
        .iter()
        .find(|(name, _)| *name == uri)
        .map_or(&[][..], |(_, data)| *data);
    File {
        uri: uri.to_string(),
        data,
        ts,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_mesh_hardware_usda_references_is_provided() {
        let usd = std::str::from_utf8(reply(HARDWARE_USD, 0.0).data).unwrap();
        let referenced: Vec<&str> = usd.split('@').skip(1).step_by(2).collect();
        assert_eq!(referenced.len(), 17);
        for uri in referenced {
            assert!(!reply(uri, 0.0).data.is_empty(), "{uri} not provided");
        }
        assert!(reply("meshes/nope.usdc", 0.0).data.is_empty());
    }

    #[test]
    fn a_file_encodes_as_dimos_files_file() {
        let bytes = encode(&File {
            uri: "a".into(),
            data: b"xy",
            ts: 1.5,
        });
        assert_eq!(
            bytes,
            [&1.5f64.to_le_bytes()[..], &1u32.to_le_bytes(), b"a", b"xy"].concat()
        );
    }
}
