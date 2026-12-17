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

//! The world's shapes file (dimos.packages.sim2.modules.view_sensor.world_shapes): the compiled world's bodies, joints, sites, geoms and meshes, read once.

use std::collections::BTreeMap;
use std::path::Path;

use serde::Deserialize;

use crate::math::{Quat, Vec3};

/// mjtJoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointKind {
    Free,
    Ball,
    Slide,
    Hinge,
}

/// mjtGeom's plane, box and mesh, which a ray scene treats apart from the rounded ones.
pub const PLANE: i32 = 0;
pub const BOX: i32 = 6;
pub const MESH: i32 = 7;

pub struct Shapes {
    pub body_names: Vec<String>,
    pub joint_names: Vec<String>,
    pub site_names: Vec<String>,
    pub gravity: Vec3,
    pub qpos0: Vec<f64>,
    pub body_parent: Vec<usize>,
    pub body_pos: Vec<Vec3>,
    pub body_quat: Vec<Quat>,
    /// -1: not a mocap body.
    pub body_mocap: Vec<i32>,
    /// -1: no joint.
    pub body_jntadr: Vec<i32>,
    pub body_jntnum: Vec<usize>,
    pub body_weld: Vec<usize>,
    pub body_geomnum: Vec<usize>,
    pub jnt_kind: Vec<JointKind>,
    pub jnt_qposadr: Vec<usize>,
    pub jnt_pos: Vec<Vec3>,
    pub jnt_axis: Vec<Vec3>,
    pub site_body: Vec<usize>,
    pub site_pos: Vec<Vec3>,
    pub site_quat: Vec<Quat>,
    pub geom_body: Vec<usize>,
    pub geom_type: Vec<i32>,
    pub geom_group: Vec<i32>,
    pub geom_alpha: Vec<f32>,
    pub geom_size: Vec<Vec3>,
    pub geom_rbound: Vec<f64>,
    pub geom_pos: Vec<Vec3>,
    pub geom_quat: Vec<Quat>,
    /// The mesh of a mesh geom, -1 otherwise.
    pub geom_mesh: Vec<i32>,
    pub mesh_vertadr: Vec<usize>,
    pub mesh_vertnum: Vec<usize>,
    pub mesh_faceadr: Vec<usize>,
    pub mesh_facenum: Vec<usize>,
    pub mesh_vert: Vec<[f32; 3]>,
    pub mesh_face: Vec<[u32; 3]>,
}

#[derive(Deserialize)]
struct Header {
    names: BTreeMap<String, Vec<String>>,
    arrays: BTreeMap<String, Array>,
}

#[derive(Deserialize)]
struct Array {
    dtype: String,
    shape: Vec<usize>,
    offset: usize,
}

/// The arrays after the header, by name.
struct Blobs<'a> {
    header: Header,
    data: &'a [u8],
}

impl Blobs<'_> {
    fn raw(&self, name: &str, dtype: &str, width: usize) -> Result<(&[u8], usize), String> {
        let array = self
            .header
            .arrays
            .get(name)
            .ok_or_else(|| format!("the shapes file has no {name}"))?;
        if array.dtype != dtype {
            return Err(format!("{name} is {}, not {dtype}", array.dtype));
        }
        let rows = array.shape.first().copied().unwrap_or(1);
        let columns: usize = array.shape.iter().skip(1).product();
        if array.shape.len() > 1 && columns != width {
            return Err(format!("{name} has {columns} columns, not {width}"));
        }
        let count = if array.shape.len() > 1 {
            rows * columns
        } else {
            rows
        };
        let size = if dtype == "f64" { 8 } else { 4 };
        let bytes = self
            .data
            .get(array.offset..array.offset + count * size)
            .ok_or_else(|| format!("{name} runs past the end of the shapes file"))?;
        Ok((bytes, count))
    }

    fn f64s(&self, name: &str, width: usize) -> Result<Vec<f64>, String> {
        let (bytes, _) = self.raw(name, "f64", width)?;
        Ok(bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|b| f64::from_le_bytes(*b))
            .collect())
    }

    fn f32s(&self, name: &str, width: usize) -> Result<Vec<f32>, String> {
        let (bytes, _) = self.raw(name, "f32", width)?;
        Ok(bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| f32::from_le_bytes(*b))
            .collect())
    }

    fn i32s_of(&self, name: &str, width: usize) -> Result<Vec<i32>, String> {
        let (bytes, _) = self.raw(name, "i32", width)?;
        Ok(bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| i32::from_le_bytes(*b))
            .collect())
    }

    fn i32s(&self, name: &str) -> Result<Vec<i32>, String> {
        self.i32s_of(name, 1)
    }

    fn i32_rows<const N: usize>(&self, name: &str) -> Result<Vec<[i32; N]>, String> {
        Ok(rows(&self.i32s_of(name, N)?))
    }

    fn indices(&self, name: &str) -> Result<Vec<usize>, String> {
        self.i32s(name)?
            .into_iter()
            .map(|i| usize::try_from(i).map_err(|_| format!("{name} holds {i}")))
            .collect()
    }

    fn rows<const N: usize>(&self, name: &str) -> Result<Vec<[f64; N]>, String> {
        Ok(rows(&self.f64s(name, N)?))
    }

    fn names(&self, kind: &str) -> Result<Vec<String>, String> {
        self.header
            .names
            .get(kind)
            .cloned()
            .ok_or_else(|| format!("the shapes file names no {kind}"))
    }
}

fn rows<T: Copy, const N: usize>(flat: &[T]) -> Vec<[T; N]> {
    flat.as_chunks::<N>().0.to_vec()
}

impl Shapes {
    pub fn read(path: &Path) -> Result<Shapes, String> {
        let bytes = std::fs::read(path)
            .map_err(|error| format!("cannot read {}: {error}", path.display()))?;
        Shapes::parse(&bytes)
    }

    pub fn parse(bytes: &[u8]) -> Result<Shapes, String> {
        let length = bytes
            .get(..8)
            .and_then(|b| b.try_into().ok())
            .map(u64::from_le_bytes)
            .ok_or("the shapes file has no header length")? as usize;
        let header: Header = bytes
            .get(8..8 + length)
            .ok_or("the shapes file's header runs past its end".to_string())
            .and_then(|b| serde_json::from_slice(b).map_err(|e| format!("bad header: {e}")))?;
        let blobs = Blobs {
            header,
            data: bytes.get(8 + length..).unwrap_or_default(),
        };
        let jnt_kind = blobs
            .i32s("jnt_type")?
            .into_iter()
            .map(|kind| match kind {
                0 => Ok(JointKind::Free),
                1 => Ok(JointKind::Ball),
                2 => Ok(JointKind::Slide),
                3 => Ok(JointKind::Hinge),
                other => Err(format!("joint type {other} is no mjtJoint")),
            })
            .collect::<Result<Vec<_>, _>>()?;
        let gravity = blobs.f64s("gravity", 1)?;
        Ok(Shapes {
            body_names: blobs.names("body")?,
            joint_names: blobs.names("joint")?,
            site_names: blobs.names("site")?,
            gravity: [0, 1, 2].map(|i| gravity.get(i).copied().unwrap_or_default()),
            qpos0: blobs.f64s("qpos0", 1)?,
            body_parent: blobs.indices("body_parent")?,
            body_pos: blobs.rows("body_pos")?,
            body_quat: blobs.rows("body_quat")?,
            body_mocap: blobs.i32s("body_mocap")?,
            body_jntadr: blobs.i32s("body_jntadr")?,
            body_jntnum: blobs.indices("body_jntnum")?,
            body_weld: blobs.indices("body_weld")?,
            body_geomnum: blobs.indices("body_geomnum")?,
            jnt_kind,
            jnt_qposadr: blobs.indices("jnt_qposadr")?,
            jnt_pos: blobs.rows("jnt_pos")?,
            jnt_axis: blobs.rows("jnt_axis")?,
            site_body: blobs.indices("site_body")?,
            site_pos: blobs.rows("site_pos")?,
            site_quat: blobs.rows("site_quat")?,
            geom_body: blobs.indices("geom_body")?,
            geom_type: blobs.i32s("geom_type")?,
            geom_group: blobs.i32s("geom_group")?,
            geom_alpha: blobs.f32s("geom_alpha", 1)?,
            geom_size: blobs.rows("geom_size")?,
            geom_rbound: blobs.f64s("geom_rbound", 1)?,
            geom_pos: blobs.rows("geom_pos")?,
            geom_quat: blobs.rows("geom_quat")?,
            geom_mesh: blobs.i32s("geom_mesh")?,
            mesh_vertadr: blobs.indices("mesh_vertadr")?,
            mesh_vertnum: blobs.indices("mesh_vertnum")?,
            mesh_faceadr: blobs.indices("mesh_faceadr")?,
            mesh_facenum: blobs.indices("mesh_facenum")?,
            mesh_vert: rows(&blobs.f32s("mesh_vert", 3)?),
            mesh_face: blobs
                .i32_rows::<3>("mesh_face")?
                .into_iter()
                .map(|face| face.map(|i| i as u32))
                .collect(),
        })
    }

    pub fn nbody(&self) -> usize {
        self.body_parent.len()
    }
}
