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

//! Builds a PointCloud2 byte-for-byte as dimos.msgs.sensor_msgs.PointCloud2.from_numpy lays it out, so Python readers decode it as any other cloud.

use dimos_module::lcm_msgs::sensor_msgs::{PointCloud2, PointField};
use dimos_module::lcm_msgs::std_msgs::{Header, Time};

use crate::constants::NS_PER_SECOND;

fn field(name: &str, offset: i32, datatype: u8) -> PointField {
    PointField {
        name: name.to_string(),
        offset,
        datatype,
        count: 1,
    }
}

/// x, y, z, intensity (always 0), offset_time, tag (always 0), line: the raw sensor-frame cloud's layout.
pub fn raw_cloud(
    points: &[[f32; 3]],
    offsets_ns: &[u32],
    lines: &[u8],
    frame_id: &str,
    stamp_s: f64,
) -> PointCloud2 {
    let fields = vec![
        field("x", 0, PointField::FLOAT32 as u8),
        field("y", 4, PointField::FLOAT32 as u8),
        field("z", 8, PointField::FLOAT32 as u8),
        field("intensity", 12, PointField::FLOAT32 as u8),
        field("offset_time", 16, PointField::UINT32 as u8),
        field("tag", 20, PointField::UINT8 as u8),
        field("line", 21, PointField::UINT8 as u8),
    ];
    // The last field (line, one byte) ends the point.
    let point_step = fields.last().map_or(0, |f| f.offset as usize + 1);
    let mut data = vec![0u8; points.len() * point_step];
    for (i, point) in points.iter().enumerate() {
        let base = i * point_step;
        data[base..base + 4].copy_from_slice(&point[0].to_le_bytes());
        data[base + 4..base + 8].copy_from_slice(&point[1].to_le_bytes());
        data[base + 8..base + 12].copy_from_slice(&point[2].to_le_bytes());
        // intensity (base+12..16) and tag (base+20) stay 0, as no simulated return has them.
        data[base + 16..base + 20].copy_from_slice(&offsets_ns[i].to_le_bytes());
        data[base + 21] = lines[i];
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
    let fields = vec![
        field("x", 0, PointField::FLOAT32 as u8),
        field("y", 4, PointField::FLOAT32 as u8),
        field("z", 8, PointField::FLOAT32 as u8),
        field("intensity", 12, PointField::FLOAT32 as u8),
        field("offset_time", 16, PointField::UINT32 as u8),
    ];
    // The last field (offset_time, four bytes) ends the point.
    let point_step = fields.last().map_or(0, |f| f.offset as usize + 4);
    let mut data = vec![0u8; points.len() * point_step];
    for (i, point) in points.iter().enumerate() {
        let base = i * point_step;
        data[base..base + 4].copy_from_slice(&point[0].to_le_bytes());
        data[base + 4..base + 8].copy_from_slice(&point[1].to_le_bytes());
        data[base + 8..base + 12].copy_from_slice(&point[2].to_le_bytes());
        data[base + 16..base + 20].copy_from_slice(&offsets_ns[i].to_le_bytes());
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
