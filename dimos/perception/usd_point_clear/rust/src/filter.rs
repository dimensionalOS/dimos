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

//! One cloud through the filter: optional voxel decimation, then every point inside a posed solid
//! is cleared. Shapes are posed into the cloud's frame once per cloud; a point is tested only
//! against the shapes whose padded bounding sphere (in the cloud's frame) holds it. The kept
//! points keep every field of the input, its stamp and its frame.

use lcm_msgs::sensor_msgs::{PointCloud2, PointField};
use nalgebra::{Isometry3, Point3, Vector3};
use rayon::prelude::*;
use rustc_hash::FxHashSet;

use crate::usd::Shape;

/// A shape posed in the cloud's frame for one cloud.
pub struct Posed {
    /// Which shape.
    pub shape: usize,
    /// cloud frame -> shape frame.
    pub shape_from_cloud: Isometry3<f32>,
    pub center: Vector3<f32>,
    pub radius_sq: f32,
}

impl Posed {
    pub fn new(index: usize, shape: &Shape, cloud_from_shape: &Isometry3<f64>) -> Self {
        let cloud_from_shape: Isometry3<f32> = cloud_from_shape.cast();
        Posed {
            shape: index,
            shape_from_cloud: cloud_from_shape.inverse(),
            center: (cloud_from_shape * Point3::from(shape.center)).coords,
            radius_sq: shape.radius * shape.radius,
        }
    }
}

/// Buffers kept across clouds, so the hot path allocates only the output.
#[derive(Default)]
pub struct Filter {
    voxels: FxHashSet<(i32, i32, i32)>,
    candidates: Vec<u32>,
    keep: Vec<bool>,
}

/// Where x, y and z sit in each point record.
pub struct Layout {
    pub offsets: [usize; 3],
    pub step: usize,
    pub count: usize,
}

impl Layout {
    pub fn of(cloud: &PointCloud2) -> Result<Self, &'static str> {
        let mut offsets = [None; 3];
        for field in &cloud.fields {
            let slot = match field.name.as_str() {
                "x" => 0,
                "y" => 1,
                "z" => 2,
                _ => continue,
            };
            if field.datatype != PointField::FLOAT32 as u8 {
                return Err("x/y/z is not float32");
            }
            offsets[slot] = usize::try_from(field.offset).ok();
        }
        let [Some(x), Some(y), Some(z)] = offsets else {
            return Err("missing an x/y/z field");
        };
        if cloud.is_bigendian {
            return Err("big-endian point data is not supported");
        }
        let step = usize::try_from(cloud.point_step).map_err(|_| "negative point_step")?;
        let count = usize::try_from(cloud.width)
            .ok()
            .zip(usize::try_from(cloud.height).ok())
            .and_then(|(w, h)| w.checked_mul(h))
            .ok_or("bad width/height")?;
        if step == 0 || [x, y, z].iter().any(|o| o + 4 > step) {
            return Err("x/y/z do not fit in point_step");
        }
        if count
            .checked_mul(step)
            .is_none_or(|needed| needed > cloud.data.len())
        {
            return Err("data is shorter than width * height * point_step");
        }
        Ok(Self {
            offsets: [x, y, z],
            step,
            count,
        })
    }

    #[inline]
    pub fn point(&self, data: &[u8], index: usize) -> Point3<f32> {
        let record = &data[index * self.step..];
        let read =
            |o: usize| f32::from_le_bytes([record[o], record[o + 1], record[o + 2], record[o + 3]]);
        Point3::new(
            read(self.offsets[0]),
            read(self.offsets[1]),
            read(self.offsets[2]),
        )
    }
}

impl Filter {
    /// The cloud with every point inside a posed shape cleared, decimated to one point per
    /// `voxel_size` cube first when it is above 0. `bound` is a sphere holding every shape.
    pub fn apply(
        &mut self,
        cloud: &PointCloud2,
        layout: &Layout,
        shapes: &[Shape],
        posed: &[Posed],
        bound: (Vector3<f32>, f32),
        voxel_size: f32,
    ) -> PointCloud2 {
        let data = &cloud.data;
        self.candidates.clear();
        if voxel_size > 0.0 {
            self.voxels.clear();
            for index in 0..layout.count {
                let p = layout.point(data, index);
                if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                    continue;
                }
                let key = (
                    (p.x / voxel_size).floor() as i32,
                    (p.y / voxel_size).floor() as i32,
                    (p.z / voxel_size).floor() as i32,
                );
                if self.voxels.insert(key) {
                    self.candidates.push(index as u32);
                }
            }
        } else {
            self.candidates.extend(0..layout.count as u32);
        }
        let (bound_center, bound_radius) = bound;
        let bound_sq = bound_radius * bound_radius;
        self.keep.resize(self.candidates.len(), true);
        self.candidates
            .par_iter()
            .zip(self.keep.par_iter_mut())
            .with_min_len(1024)
            .for_each(|(&index, keep)| {
                let p = layout.point(data, index as usize);
                *keep = (p.coords - bound_center).norm_squared() > bound_sq
                    || !posed.iter().any(|shape| {
                        (p.coords - shape.center).norm_squared() <= shape.radius_sq
                            && shapes[shape.shape]
                                .solid
                                .contains(&(shape.shape_from_cloud * p))
                    });
            });
        let kept = self.keep.iter().filter(|k| **k).count();
        let mut out = Vec::with_capacity(kept * layout.step);
        for (&index, _) in self
            .candidates
            .iter()
            .zip(&self.keep)
            .filter(|(_, keep)| **keep)
        {
            let start = index as usize * layout.step;
            out.extend_from_slice(&data[start..start + layout.step]);
        }
        PointCloud2 {
            header: cloud.header.clone(),
            height: 1,
            width: kept as i32,
            fields: cloud.fields.clone(),
            is_bigendian: false,
            point_step: cloud.point_step,
            row_step: (kept * layout.step) as i32,
            data: out,
            is_dense: cloud.is_dense,
        }
    }
}

/// A sphere holding every posed shape's sphere.
pub fn bound_of(posed: &[Posed]) -> (Vector3<f32>, f32) {
    if posed.is_empty() {
        return (Vector3::zeros(), -1.0);
    }
    let (mut low, mut high) = (Vector3::repeat(f32::MAX), Vector3::repeat(f32::MIN));
    for shape in posed {
        let r = shape.radius_sq.sqrt();
        low = low.inf(&(shape.center - Vector3::repeat(r)));
        high = high.sup(&(shape.center + Vector3::repeat(r)));
    }
    let center = (low + high) / 2.0;
    let radius = posed
        .iter()
        .map(|s| (s.center - center).norm() + s.radius_sq.sqrt())
        .fold(0.0, f32::max);
    (center, radius)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::Solid;
    use lcm_msgs::std_msgs::Header;
    use nalgebra::{Translation3, UnitQuaternion};

    pub fn cloud(points: &[[f32; 3]]) -> PointCloud2 {
        let field = |name: &str, offset: i32| PointField {
            name: name.into(),
            offset,
            datatype: PointField::FLOAT32 as u8,
            count: 1,
        };
        // An intensity after xyz, which the output must carry through.
        let data: Vec<u8> = points
            .iter()
            .enumerate()
            .flat_map(|(i, p)| [p[0], p[1], p[2], i as f32])
            .flat_map(f32::to_le_bytes)
            .collect();
        PointCloud2 {
            header: Header {
                frame_id: "lidar".into(),
                ..Header::default()
            },
            height: 1,
            width: points.len() as i32,
            fields: vec![
                field("x", 0),
                field("y", 4),
                field("z", 8),
                field("intensity", 12),
            ],
            is_bigendian: false,
            point_step: 16,
            row_step: 16 * points.len() as i32,
            data,
            is_dense: true,
        }
    }

    #[test]
    fn clears_points_inside_posed_shapes_after_voxel_decimation_keeping_every_field() {
        let sphere = Shape {
            prim: "/ball".into(),
            anchors: vec![],
            solid: Solid::Sphere { radius: 0.5 },
            center: Vector3::zeros(),
            radius: 0.5,
        };
        // The ball sits 2 m along x in the lidar frame.
        let pose =
            Isometry3::from_parts(Translation3::new(2.0, 0.0, 0.0), UnitQuaternion::identity());
        let shapes = [sphere];
        let posed = [Posed::new(0, &shapes[0], &pose)];
        let input = cloud(&[
            [2.0, 0.0, 0.0],
            [2.4, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.01, 0.01, 0.0],
            [f32::NAN, 0.0, 0.0],
        ]);
        let layout = Layout::of(&input).unwrap();
        let mut filter = Filter::default();
        let kept = filter.apply(&input, &layout, &shapes, &posed, bound_of(&posed), 0.0);
        let intensities: Vec<f32> = kept
            .data
            .chunks(16)
            .map(|r| f32::from_le_bytes(r[12..16].try_into().unwrap()))
            .collect();
        assert_eq!(intensities, vec![2.0, 3.0, 4.0]);
        assert_eq!(kept.header.frame_id, "lidar");
        // 0.1 m voxels merge the two points near the origin and drop the NaN.
        let decimated = filter.apply(&input, &layout, &shapes, &posed, bound_of(&posed), 0.1);
        assert_eq!(decimated.width, 1);
    }
}
