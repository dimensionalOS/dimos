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

//! A message-free point cloud (sensor_msgs/PointCloud2 minus the header) and masking it in one pass.

use std::mem::size_of;

use lcm_msgs::sensor_msgs as msg;

use super::{Error, PosedBody};

/// One field of a point (sensor_msgs/PointField).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PointField {
    pub name: String,
    /// Bytes from the start of the point.
    pub offset: u32,
    /// One of the `PointField::INT8..=FLOAT64` constants.
    pub datatype: u8,
    pub count: u32,
}

// The datatype codes are sensor_msgs/PointField's, which lcm-msgs carries as i8.
impl PointField {
    pub const INT8: u8 = msg::PointField::INT8 as u8;
    pub const UINT8: u8 = msg::PointField::UINT8 as u8;
    pub const INT16: u8 = msg::PointField::INT16 as u8;
    pub const UINT16: u8 = msg::PointField::UINT16 as u8;
    pub const INT32: u8 = msg::PointField::INT32 as u8;
    pub const UINT32: u8 = msg::PointField::UINT32 as u8;
    pub const FLOAT32: u8 = msg::PointField::FLOAT32 as u8;
    pub const FLOAT64: u8 = msg::PointField::FLOAT64 as u8;
}

// An xyz point is three float32s, packed.
const FLOAT32_BYTES: u32 = size_of::<f32>() as u32;
const XYZ_POINT_BYTES: u32 = size_of::<[f32; 3]>() as u32;

/// A point cloud laid out as sensor_msgs/PointCloud2, without the header.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PointCloud {
    pub height: u32,
    pub width: u32,
    pub fields: Vec<PointField>,
    pub is_bigendian: bool,
    /// Bytes per point.
    pub point_step: u32,
    /// Bytes per row.
    pub row_step: u32,
    pub data: Vec<u8>,
    pub is_dense: bool,
}

impl PointCloud {
    /// An unorganized little-endian float32 x/y/z cloud.
    pub fn from_xyz(points: &[[f32; 3]]) -> PointCloud {
        let field = |name: &str, offset| PointField {
            name: name.into(),
            offset,
            datatype: PointField::FLOAT32,
            count: 1,
        };
        let width = u32::try_from(points.len()).unwrap_or(u32::MAX);
        let points = points.get(..width as usize).unwrap_or(points);
        PointCloud {
            height: 1,
            width,
            fields: vec![
                field("x", 0),
                field("y", FLOAT32_BYTES),
                field("z", 2 * FLOAT32_BYTES),
            ],
            is_bigendian: false,
            point_step: XYZ_POINT_BYTES,
            row_step: width.saturating_mul(XYZ_POINT_BYTES),
            data: points
                .iter()
                .flatten()
                .flat_map(|v| v.to_le_bytes())
                .collect(),
            is_dense: true,
        }
    }

    /// Number of points (width * height).
    pub fn len(&self) -> usize {
        self.width as usize * self.height as usize
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// What [`mask_cloud`] does with the points on the body.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Keep only the points off the body, as an unorganized cloud (height 1).
    Filter,
    /// Keep every point and append a label field: k on `label_names()[k - 1]`, 0 off the body.
    Label,
}

/// Where x/y/z are and how to read them, checked against the data's length.
#[derive(Debug, Clone, Copy)]
struct Layout {
    xyz: [usize; 3],
    float64: bool,
    big_endian: bool,
    point_step: usize,
    row_step: usize,
    /// bytes of points in a row (width * point_step)
    row_bytes: usize,
    height: usize,
    points: usize,
}

fn layout(cloud: &PointCloud) -> Result<Layout, Error> {
    let bad = |why: String| Err(Error::BadCloud(why));
    let point_step = cloud.point_step as usize;
    let mut xyz = [0usize; 3];
    let mut datatype = 0u8;
    for (slot, name) in xyz.iter_mut().zip(["x", "y", "z"]) {
        let field = cloud
            .fields
            .iter()
            .find(|f| f.name == name)
            .ok_or(Error::MissingField(name))?;
        let size = match field.datatype {
            PointField::FLOAT32 => size_of::<f32>(),
            PointField::FLOAT64 => size_of::<f64>(),
            other => {
                return bad(format!(
                "field {name:?} has datatype {other}; x/y/z must be FLOAT32 ({}) or FLOAT64 ({})",
                PointField::FLOAT32,
                PointField::FLOAT64
            ))
            }
        };
        if datatype != 0 && datatype != field.datatype {
            return bad("x, y and z have different datatypes".into());
        }
        datatype = field.datatype;
        if field.count == 0 || field.offset as usize + size > point_step {
            return bad(format!(
                "field {name:?} at offset {} does not fit point_step {point_step}",
                field.offset
            ));
        }
        *slot = field.offset as usize;
    }
    let (width, height) = (cloud.width as usize, cloud.height as usize);
    let row_bytes = width
        .checked_mul(point_step)
        .ok_or(Error::BadCloud("width * point_step overflows".into()))?;
    // a single row may leave row_step unset
    let row_step = if height <= 1 {
        row_bytes.max(cloud.row_step as usize)
    } else {
        cloud.row_step as usize
    };
    if row_step < row_bytes {
        return bad(format!(
            "row_step {row_step} < width {width} * point_step {point_step}"
        ));
    }
    let needed = match height {
        0 => Some(0),
        h => (h - 1)
            .checked_mul(row_step)
            .and_then(|b| b.checked_add(row_bytes)),
    }
    .ok_or(Error::BadCloud("height * row_step overflows".into()))?;
    if cloud.data.len() < needed {
        return bad(format!(
            "data holds {} bytes, the layout needs {needed}",
            cloud.data.len()
        ));
    }
    Ok(Layout {
        xyz,
        float64: datatype == PointField::FLOAT64,
        big_endian: cloud.is_bigendian,
        point_step,
        row_step,
        row_bytes,
        height,
        points: width * height,
    })
}

#[inline(always)]
fn read<const FLOAT64: bool, const BIG: bool>(point: &[u8], at: usize) -> f64 {
    // the layout check makes every read fit; NaN (off the body) otherwise
    if FLOAT64 {
        match point
            .get(at..at + 8)
            .and_then(|b| <[u8; 8]>::try_from(b).ok())
        {
            Some(b) if BIG => f64::from_be_bytes(b),
            Some(b) => f64::from_le_bytes(b),
            None => f64::NAN,
        }
    } else {
        match point
            .get(at..at + 4)
            .and_then(|b| <[u8; 4]>::try_from(b).ok())
        {
            Some(b) if BIG => f32::from_be_bytes(b) as f64,
            Some(b) => f32::from_le_bytes(b) as f64,
            None => f64::NAN,
        }
    }
}

fn visit_as<const FLOAT64: bool, const BIG: bool>(
    data: &[u8],
    layout: &Layout,
    mut each: impl FnMut(usize, &[u8], [f64; 3]),
) {
    let [x, y, z] = layout.xyz;
    for row in 0..layout.height {
        let row_start = row * layout.row_step;
        let Some(row) = data.get(row_start..row_start + layout.row_bytes) else {
            return;
        };
        for (i, point) in row.chunks_exact(layout.point_step).enumerate() {
            let xyz = [
                read::<FLOAT64, BIG>(point, x),
                read::<FLOAT64, BIG>(point, y),
                read::<FLOAT64, BIG>(point, z),
            ];
            each(row_start + i * layout.point_step, point, xyz);
        }
    }
}

/// Calls `each` with every point's offset in `data`, bytes and x/y/z, in order, with the reader picked once per cloud.
fn visit(data: &[u8], layout: &Layout, each: impl FnMut(usize, &[u8], [f64; 3])) {
    match (layout.float64, layout.big_endian) {
        (false, false) => visit_as::<false, false>(data, layout, each),
        (false, true) => visit_as::<false, true>(data, layout, each),
        (true, false) => visit_as::<true, false>(data, layout, each),
        (true, true) => visit_as::<true, true>(data, layout, each),
    }
}

/// The label of every point, into `labels` (cleared first, so its allocation is reused).
pub fn cloud_labels_into(
    posed: &PosedBody,
    cloud: &PointCloud,
    labels: &mut Vec<u32>,
) -> Result<(), Error> {
    let layout = layout(cloud)?;
    labels.clear();
    labels.reserve(layout.points);
    visit(&cloud.data, &layout, |_, _, p| labels.push(posed.label(p)));
    Ok(())
}

/// The label of every point: k on `posed.label_names()[k - 1]`, 0 off the body.
pub fn cloud_labels(posed: &PosedBody, cloud: &PointCloud) -> Result<Vec<u32>, Error> {
    let mut labels = Vec::new();
    cloud_labels_into(posed, cloud, &mut labels)?;
    Ok(labels)
}

/// The smallest unsigned datatype (and its size) that holds labels up to `count`.
fn label_type(count: usize) -> (u8, usize) {
    if count <= u8::MAX as usize {
        (PointField::UINT8, size_of::<u8>())
    } else if count <= u16::MAX as usize {
        (PointField::UINT16, size_of::<u16>())
    } else {
        (PointField::UINT32, size_of::<u32>())
    }
}

#[inline(always)]
fn write_label(out: &mut [u8], label: u32, big_endian: bool) {
    match (out.len(), big_endian) {
        (1, _) => out.copy_from_slice(&[label as u8]),
        (2, false) => out.copy_from_slice(&(label as u16).to_le_bytes()),
        (2, true) => out.copy_from_slice(&(label as u16).to_be_bytes()),
        (4, false) => out.copy_from_slice(&label.to_le_bytes()),
        (4, true) => out.copy_from_slice(&label.to_be_bytes()),
        _ => {}
    }
}

/// The new cloud, from a per-point label source (called once per point, in order).
fn write(
    label_count: usize,
    label_field_name: &str,
    cloud: &PointCloud,
    layout: &Layout,
    mode: Mode,
    mut label_of: impl FnMut([f64; 3]) -> u32,
) -> Result<PointCloud, Error> {
    let too_big = || Error::BadCloud("the output does not fit u32 sizes".into());
    match mode {
        Mode::Filter => {
            let mut data = Vec::with_capacity(layout.points * layout.point_step);
            // kept points are copied as runs of neighbours, not one by one
            let step = layout.point_step;
            let mut run = 0..0;
            visit(&cloud.data, layout, |start, _, p| {
                if label_of(p) != 0 {
                    data.extend_from_slice(cloud.data.get(run.clone()).unwrap_or(&[]));
                    run = start + step..start + step;
                } else if start == run.end {
                    run.end += step;
                } else {
                    data.extend_from_slice(cloud.data.get(run.clone()).unwrap_or(&[]));
                    run = start..start + step;
                }
            });
            data.extend_from_slice(cloud.data.get(run).unwrap_or(&[]));
            let kept = data.len() / layout.point_step.max(1);
            Ok(PointCloud {
                height: 1,
                width: u32::try_from(kept).map_err(|_| too_big())?,
                fields: cloud.fields.clone(),
                is_bigendian: cloud.is_bigendian,
                point_step: cloud.point_step,
                row_step: u32::try_from(data.len()).map_err(|_| too_big())?,
                data,
                is_dense: cloud.is_dense,
            })
        }
        Mode::Label => {
            let (datatype, size) = label_type(label_count);
            let point_step = layout.point_step + size;
            let big_endian = cloud.is_bigendian;
            // sized once and filled in place: each output point is the input point then its label
            let mut data = vec![0u8; layout.points * point_step];
            let mut outputs = data.chunks_exact_mut(point_step);
            visit(&cloud.data, layout, |_, point, p| {
                if let Some((copy, label)) = outputs
                    .next()
                    .and_then(|out| out.split_at_mut_checked(point.len()))
                {
                    copy.copy_from_slice(point);
                    write_label(label, label_of(p), big_endian);
                }
            });
            let mut fields = Vec::with_capacity(cloud.fields.len() + 1);
            fields.extend_from_slice(&cloud.fields);
            fields.push(PointField {
                name: label_field_name.to_string(),
                offset: cloud.point_step,
                datatype,
                count: 1,
            });
            Ok(PointCloud {
                height: cloud.height,
                width: cloud.width,
                fields,
                is_bigendian: big_endian,
                point_step: u32::try_from(point_step).map_err(|_| too_big())?,
                row_step: u32::try_from(cloud.width as usize * point_step)
                    .map_err(|_| too_big())?,
                data,
                is_dense: cloud.is_dense,
            })
        }
    }
}

/// A new cloud with every field and byte of `cloud` kept: [`Mode::Filter`] drops the points on the body, [`Mode::Label`] appends the label field (named `posed.label_field_name()`, UINT8/16/32 at the old point_step).
pub fn mask_cloud(posed: &PosedBody, cloud: &PointCloud, mode: Mode) -> Result<PointCloud, Error> {
    let layout = layout(cloud)?;
    let names = posed.label_names();
    write(
        names.len(),
        posed.label_field_name(),
        cloud,
        &layout,
        mode,
        |p| posed.label(p),
    )
}

/// [`mask_cloud`] from labels already computed (one per point, as [`cloud_labels`] gives), for a body whose [`Body::label_names`](super::Body::label_names) are `label_names`.
pub fn mask_cloud_with_labels(
    label_names: &[String],
    cloud: &PointCloud,
    labels: &[u32],
    mode: Mode,
) -> Result<PointCloud, Error> {
    let layout = layout(cloud)?;
    if labels.len() != layout.points {
        return Err(Error::BadLabels(format!(
            "{} labels for {} points",
            labels.len(),
            layout.points
        )));
    }
    let count = label_names.len();
    if let Some(label) = labels.iter().find(|&&l| l as usize > count) {
        return Err(Error::BadLabels(format!(
            "label {label} but the body has {count} links"
        )));
    }
    let mut labels = labels.iter();
    let field_name = super::label_field_name(label_names);
    write(count, &field_name, cloud, &layout, mode, |_| {
        labels.next().copied().unwrap_or(0)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_label_type_is_the_smallest_that_fits() {
        assert_eq!(label_type(0), (PointField::UINT8, 1));
        assert_eq!(label_type(255), (PointField::UINT8, 1));
        assert_eq!(label_type(256), (PointField::UINT16, 2));
        assert_eq!(label_type(65_535), (PointField::UINT16, 2));
        assert_eq!(label_type(65_536), (PointField::UINT32, 4));
    }
}
