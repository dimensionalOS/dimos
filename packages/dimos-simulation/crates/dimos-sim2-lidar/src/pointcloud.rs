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

//! Builds a PointCloud2 byte-for-byte as dimos.msgs.sensor_msgs.PointCloud2.from_numpy lays it out, so Python readers decode it as any other cloud.

use dimos_module::lcm_msgs::sensor_msgs::{PointCloud2, PointField};
use dimos_module::lcm_msgs::std_msgs::{Header, Time};

use crate::constants::NS_PER_SECOND;

/// Bytes one value of a PointField datatype takes.
fn datatype_size(datatype: i8) -> usize {
    match datatype {
        PointField::INT8 | PointField::UINT8 => std::mem::size_of::<u8>(),
        PointField::INT16 | PointField::UINT16 => std::mem::size_of::<u16>(),
        PointField::INT32 | PointField::UINT32 | PointField::FLOAT32 => std::mem::size_of::<u32>(),
        PointField::FLOAT64 => std::mem::size_of::<f64>(),
        _ => panic!("unknown PointField datatype {datatype}"),
    }
}

/// The fields packed back to back in this order, as from_numpy packs a structured array, and the point step they add up to.
fn packed(layout: &[(&str, i8)]) -> (Vec<PointField>, usize) {
    let mut offset = 0;
    let fields = layout
        .iter()
        .map(|&(name, datatype)| {
            let field = PointField {
                name: name.to_string(),
                offset: offset as i32,
                datatype: datatype as u8,
                count: 1,
            };
            offset += datatype_size(datatype);
            field
        })
        .collect();
    (fields, offset)
}

/// Where field ``name`` starts in a point.
fn offset_of(fields: &[PointField], name: &str) -> usize {
    fields
        .iter()
        .find(|field| field.name == name)
        .map(|field| field.offset as usize)
        .expect("every written field is in the layout")
}

fn put(point: &mut [u8], at: usize, bytes: &[u8]) {
    point[at..at + bytes.len()].copy_from_slice(bytes);
}

/// x, y, z, intensity (always 0), offset_time, tag (always 0), line: the raw sensor-frame cloud's layout.
pub fn raw_cloud(
    points: &[[f32; 3]],
    offsets_ns: &[u32],
    lines: &[u8],
    frame_id: &str,
    stamp_s: f64,
) -> PointCloud2 {
    let (fields, point_step) = packed(&[
        ("x", PointField::FLOAT32),
        ("y", PointField::FLOAT32),
        ("z", PointField::FLOAT32),
        ("intensity", PointField::FLOAT32),
        ("offset_time", PointField::UINT32),
        ("tag", PointField::UINT8),
        ("line", PointField::UINT8),
    ]);
    let x = offset_of(&fields, "x");
    let y = offset_of(&fields, "y");
    let z = offset_of(&fields, "z");
    let offset_time = offset_of(&fields, "offset_time");
    let line = offset_of(&fields, "line");
    let mut data = vec![0u8; points.len() * point_step];
    for (i, point) in data.chunks_exact_mut(point_step).enumerate() {
        put(point, x, &points[i][0].to_le_bytes());
        put(point, y, &points[i][1].to_le_bytes());
        put(point, z, &points[i][2].to_le_bytes());
        // intensity and tag stay 0, as no simulated return has them.
        put(point, offset_time, &offsets_ns[i].to_le_bytes());
        put(point, line, &[lines[i]]);
    }
    assemble(
        fields,
        point_step as i32,
        data,
        points.len(),
        frame_id,
        stamp_s,
    )
}

/// x, y, z, intensity (always 0), offset_time: the world-frame truth cloud's layout (no tag/line).
pub fn world_cloud(
    points: &[[f32; 3]],
    offsets_ns: &[u32],
    frame_id: &str,
    stamp_s: f64,
) -> PointCloud2 {
    let (fields, point_step) = packed(&[
        ("x", PointField::FLOAT32),
        ("y", PointField::FLOAT32),
        ("z", PointField::FLOAT32),
        ("intensity", PointField::FLOAT32),
        ("offset_time", PointField::UINT32),
    ]);
    let x = offset_of(&fields, "x");
    let y = offset_of(&fields, "y");
    let z = offset_of(&fields, "z");
    let offset_time = offset_of(&fields, "offset_time");
    let mut data = vec![0u8; points.len() * point_step];
    for (i, point) in data.chunks_exact_mut(point_step).enumerate() {
        put(point, x, &points[i][0].to_le_bytes());
        put(point, y, &points[i][1].to_le_bytes());
        put(point, z, &points[i][2].to_le_bytes());
        put(point, offset_time, &offsets_ns[i].to_le_bytes());
    }
    assemble(
        fields,
        point_step as i32,
        data,
        points.len(),
        frame_id,
        stamp_s,
    )
}

fn assemble(
    fields: Vec<PointField>,
    point_step: i32,
    data: Vec<u8>,
    count: usize,
    frame_id: &str,
    stamp_s: f64,
) -> PointCloud2 {
    let sec = stamp_s.floor() as i32;
    let nsec = ((stamp_s - stamp_s.floor()) * NS_PER_SECOND as f64).round() as i32;
    PointCloud2 {
        header: Header {
            seq: 0,
            stamp: Time { sec, nsec },
            frame_id: frame_id.to_string(),
        },
        height: if count > 0 { 1 } else { 0 },
        width: count as i32,
        fields,
        is_bigendian: false,
        point_step,
        row_step: point_step * count as i32,
        data,
        is_dense: true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_cloud_lays_out_fields_as_python_does() {
        let cloud = raw_cloud(&[[1.0, 2.0, 3.0]], &[42], &[5], "lidar", 10.5);
        assert_eq!(cloud.point_step, 22);
        assert_eq!(cloud.width, 1);
        assert_eq!(cloud.data.len(), 22);
        assert_eq!(
            f32::from_le_bytes(cloud.data[0..4].try_into().unwrap()),
            1.0
        );
        assert_eq!(
            f32::from_le_bytes(cloud.data[8..12].try_into().unwrap()),
            3.0
        );
        assert_eq!(
            u32::from_le_bytes(cloud.data[16..20].try_into().unwrap()),
            42
        );
        assert_eq!(cloud.data[21], 5);
        assert_eq!(cloud.header.stamp.sec, 10);
    }

    #[test]
    fn world_cloud_has_no_tag_or_line_field() {
        let cloud = world_cloud(&[[0.0, 0.0, 0.0]], &[7], "world", 0.0);
        assert_eq!(cloud.point_step, 20);
        assert_eq!(cloud.fields.len(), 5);
    }
}
