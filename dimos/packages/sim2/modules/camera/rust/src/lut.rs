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

//! Blender's "AgX Base sRGB" view as look.py stores it (agx_base_srgb.npz): the LUT, its Linear Rec.709 -> E-Gamut matrix and its lg2 range.

use std::io::Read;
use std::path::Path;

/// The AgX tables the tone pass reads.
pub struct Agx {
    /// Edge length of the cubic LUT.
    pub size: u32,
    /// RGB code values in [0, 1], red slowest (index (r * size + g) * size + b).
    pub lut: Vec<[f32; 3]>,
    /// Linear Rec.709 -> E-Gamut, row-major.
    pub rec709_to_egamut: [[f32; 3]; 3],
    /// The lg2 allocation's low and high stops.
    pub log2_range: [f32; 2],
}

/// One .npy array: its shape and its values as f64.
struct Array {
    shape: Vec<usize>,
    values: Vec<f64>,
}

fn npy(bytes: &[u8]) -> Result<Array, String> {
    let magic = b"\x93NUMPY";
    if bytes.get(..magic.len()) != Some(magic.as_slice()) {
        return Err("not a .npy array".into());
    }
    let major = *bytes.get(6).ok_or("a truncated .npy header")?;
    let (length, start) = if major == 1 {
        let raw: [u8; 2] = bytes
            .get(8..10)
            .and_then(|b| b.try_into().ok())
            .ok_or("a truncated .npy header")?;
        (u16::from_le_bytes(raw) as usize, 10)
    } else {
        let raw: [u8; 4] = bytes
            .get(8..12)
            .and_then(|b| b.try_into().ok())
            .ok_or("a truncated .npy header")?;
        (u32::from_le_bytes(raw) as usize, 12)
    };
    let header = std::str::from_utf8(
        bytes
            .get(start..start + length)
            .ok_or("a truncated .npy header")?,
    )
    .map_err(|e| e.to_string())?;
    if header.contains("'fortran_order': True") {
        return Err("a Fortran-ordered .npy array".into());
    }
    let descr = field(header, "'descr':").ok_or("a .npy header without descr")?;
    let shape: Vec<usize> = header
        .split("'shape':")
        .nth(1)
        .and_then(|rest| rest.split(['(', ')']).nth(1))
        .ok_or("a .npy header without shape")?
        .split(',')
        .filter(|part| !part.trim().is_empty())
        .map(|part| part.trim().parse::<usize>().map_err(|e| e.to_string()))
        .collect::<Result<_, _>>()?;
    let data = bytes
        .get(start + length..)
        .ok_or("a .npy array without data")?;
    let values: Vec<f64> = match descr.as_str() {
        "<u2" => data
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| f64::from(u16::from_le_bytes(*c)))
            .collect(),
        "<f8" => data
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| f64::from_le_bytes(*c))
            .collect(),
        "<f4" => data
            .as_chunks::<4>()
            .0
            .iter()
            .map(|c| f64::from(f32::from_le_bytes(*c)))
            .collect(),
        other => return Err(format!("a .npy array of {other}, not u2, f4 or f8")),
    };
    if values.len() != shape.iter().product::<usize>() {
        return Err("a .npy array whose data does not fill its shape".into());
    }
    Ok(Array { shape, values })
}

/// The quoted value after `key` in a .npy header's dict.
fn field(header: &str, key: &str) -> Option<String> {
    let rest = header.split(key).nth(1)?;
    Some(rest.split('\'').nth(1)?.to_string())
}

fn member(archive: &mut zip::ZipArchive<std::fs::File>, name: &str) -> Result<Array, String> {
    let mut file = archive.by_name(name).map_err(|e| format!("{name}: {e}"))?;
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes).map_err(|e| e.to_string())?;
    npy(&bytes).map_err(|e| format!("{name}: {e}"))
}

impl Agx {
    pub fn read(path: &Path) -> Result<Agx, String> {
        let file = std::fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut archive =
            zip::ZipArchive::new(file).map_err(|e| format!("{}: {e}", path.display()))?;
        let lut = member(&mut archive, "lut.npy")?;
        let matrix = member(&mut archive, "rec709_to_egamut.npy")?;
        let range = member(&mut archive, "log2_range.npy")?;
        let size = *lut.shape.first().ok_or("an empty LUT")?;
        if lut.shape != [size, size, size, 3] || matrix.shape != [3, 3] || range.shape != [2] {
            return Err("the AgX tables are not a cube of RGB, a 3x3 matrix and two stops".into());
        }
        let code = |v: f64| (v / f64::from(u16::MAX)) as f32;
        let m = |i: usize| matrix.values.get(i).copied().unwrap_or_default() as f32;
        Ok(Agx {
            size: size as u32,
            lut: lut
                .values
                .as_chunks::<3>()
                .0
                .iter()
                .map(|&[r, g, b]| [code(r), code(g), code(b)])
                .collect(),
            rec709_to_egamut: [[m(0), m(1), m(2)], [m(3), m(4), m(5)], [m(6), m(7), m(8)]],
            log2_range: [
                range.values.first().copied().unwrap_or_default() as f32,
                range.values.get(1).copied().unwrap_or_default() as f32,
            ],
        })
    }
}
