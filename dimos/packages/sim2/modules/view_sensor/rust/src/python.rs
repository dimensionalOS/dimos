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

//! The Python extension module sim2_ray_scene: Scene (RayScene's cast) and Lidar (SimLidar's sweep).

use numpy::ndarray::Array2;
use numpy::{Complex64, IntoPyArray, PyArray1, PyArray2, PyReadonlyArray2, PyUntypedArrayMethods};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::embree::Mesh;
use crate::lidar::{Lidar, Returns};
use crate::pattern::Pattern;
use crate::scene::{Body, Poses, RoundedGeom, Scene};
use crate::shapes::{Mat3, Rounded, Vec3};

/// An (n, N) array's rows.
fn rows<const N: usize, T: numpy::Element + Copy>(
    array: &PyReadonlyArray2<'_, T>,
    name: &str,
) -> PyResult<Vec<[T; N]>> {
    if array.shape()[1] != N {
        return Err(PyValueError::new_err(format!(
            "{name} must have {N} columns, not {}",
            array.shape()[1]
        )));
    }
    Ok(array
        .as_array()
        .rows()
        .into_iter()
        .map(|row| std::array::from_fn(|i| row[i]))
        .collect())
}

/// The poses a cast reads, each body, plane and rounded geom's world position (n, 3) and row-major rotation (n, 9).
type PoseArrays<'py> = (
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
);

/// Each ray's distance (-1 on a miss) and hit normal.
type Hits<'py> = (Bound<'py, PyArray1<f64>>, Bound<'py, PyArray2<f64>>);

struct OwnedPoses {
    body_pos: Vec<Vec3>,
    body_mat: Vec<Mat3>,
    plane_pos: Vec<Vec3>,
    plane_mat: Vec<Mat3>,
    rounded_pos: Vec<Vec3>,
    rounded_mat: Vec<Mat3>,
}

impl OwnedPoses {
    fn new(scene: &Scene, arrays: &PoseArrays<'_>) -> PyResult<OwnedPoses> {
        let poses = OwnedPoses {
            body_pos: rows(&arrays.0, "body positions")?,
            body_mat: rows(&arrays.1, "body rotations")?,
            plane_pos: rows(&arrays.2, "plane positions")?,
            plane_mat: rows(&arrays.3, "plane rotations")?,
            rounded_pos: rows(&arrays.4, "rounded geom positions")?,
            rounded_mat: rows(&arrays.5, "rounded geom rotations")?,
        };
        let counts = [
            (
                poses.body_pos.len(),
                poses.body_mat.len(),
                scene.bodies.len(),
            ),
            (
                poses.plane_pos.len(),
                poses.plane_mat.len(),
                scene.planes.len(),
            ),
            (
                poses.rounded_pos.len(),
                poses.rounded_mat.len(),
                scene.rounded.len(),
            ),
        ];
        if counts
            .iter()
            .any(|&(pos, mat, want)| pos != want || mat != want)
        {
            return Err(PyValueError::new_err(format!(
                "the poses (positions, rotations, scene's count) per bodies, planes and rounded geoms are {counts:?}"
            )));
        }
        Ok(poses)
    }

    fn view(&self) -> Poses<'_> {
        Poses {
            body_pos: &self.body_pos,
            body_mat: &self.body_mat,
            plane_pos: &self.plane_pos,
            plane_mat: &self.plane_mat,
            rounded_pos: &self.rounded_pos,
            rounded_mat: &self.rounded_mat,
        }
    }
}

#[pyclass(name = "Scene", module = "sim2_ray_scene", frozen)]
struct PyScene {
    scene: Scene,
}

#[pymethods]
impl PyScene {
    /// Static triangles (world frame, no faces for no BVH), each moving body's triangles in its frame with their bounding radius, plane half sizes, and rounded geoms' mjtGeom types, sizes and bounding radii.
    #[new]
    fn new(
        fixed: (PyReadonlyArray2<'_, f32>, PyReadonlyArray2<'_, u32>),
        bodies: Vec<(PyReadonlyArray2<'_, f32>, PyReadonlyArray2<'_, u32>, f64)>,
        plane_sizes: PyReadonlyArray2<'_, f64>,
        rounded: (Vec<i32>, PyReadonlyArray2<'_, f64>, Vec<f64>),
    ) -> PyResult<PyScene> {
        let (rounded_types, rounded_sizes, rounded_radii) = rounded;
        let rounded_sizes = rows::<3, f64>(&rounded_sizes, "rounded geom sizes")?;
        if rounded_types.len() != rounded_sizes.len() || rounded_sizes.len() != rounded_radii.len()
        {
            return Err(PyValueError::new_err(
                "each rounded geom needs its type, size and radius",
            ));
        }
        let fixed_faces = rows::<3, u32>(&fixed.1, "static faces")?;
        let fixed = if fixed_faces.is_empty() {
            None
        } else {
            Some(Mesh::new(
                &rows::<3, f32>(&fixed.0, "static vertices")?,
                &fixed_faces,
            ))
        };
        let mut moving = Vec::with_capacity(bodies.len());
        for (vertices, faces, radius) in &bodies {
            moving.push(Body {
                mesh: Mesh::new(
                    &rows::<3, f32>(vertices, "body vertices")?,
                    &rows::<3, u32>(faces, "body faces")?,
                ),
                radius: *radius,
            });
        }
        let mut geoms = Vec::with_capacity(rounded_types.len());
        for ((kind, size), radius) in rounded_types.iter().zip(rounded_sizes).zip(rounded_radii) {
            let kind = Rounded::from_mjtgeom(*kind).ok_or_else(|| {
                PyValueError::new_err(format!(
                    "mjtGeom {kind} is not a sphere, capsule, ellipsoid or cylinder"
                ))
            })?;
            geoms.push(RoundedGeom { kind, size, radius });
        }
        let planes = rows::<3, f64>(&plane_sizes, "plane sizes")?;
        Ok(PyScene {
            scene: Scene {
                fixed,
                bodies: moving,
                planes,
                rounded: geoms,
            },
        })
    }

    /// Distance (-1 on a miss) and hit normal of each world-frame unit direction from `origin`, the scene posed by `poses`.
    fn cast<'py>(
        &self,
        py: Python<'py>,
        origin: [f64; 3],
        directions: PyReadonlyArray2<'py, f64>,
        max_range: f64,
        poses: PoseArrays<'py>,
    ) -> PyResult<Hits<'py>> {
        let directions = rows::<3, f64>(&directions, "directions")?;
        let poses = OwnedPoses::new(&self.scene, &poses)?;
        let scene = &self.scene;
        let hits = py.allow_threads(|| scene.cast(&poses.view(), origin, &directions, max_range));
        let dist: Vec<f64> = hits.iter().map(|hit| hit.0).collect();
        let normals: Vec<f64> = hits.iter().flat_map(|hit| hit.1).collect();
        let normals = Array2::from_shape_vec((hits.len(), 3), normals).expect("3 per hit");
        Ok((dist.into_pyarray(py), normals.into_pyarray(py)))
    }
}

/// How a lidar fires: SimLidar's ReturnModel, its seed, the global index of its first point and its lens height.
type Firing<'py> = (Bound<'py, PyAny>, u64, u64, f64);

fn lidar_of(pattern: Pattern, firing: Firing<'_>) -> PyResult<PyLidar> {
    let (model, seed, next, lens_height) = firing;
    let returns = Returns {
        blind_range: model.getattr("blind_range")?.extract()?,
        max_range: model.getattr("max_range")?.extract()?,
        noise_floor_m: model.getattr("noise_floor_m")?.extract()?,
        noise_per_m: model.getattr("noise_per_m")?.extract()?,
        incidence_exponent: model.getattr("incidence_exponent")?.extract()?,
        incidence_deg: model.getattr("incidence_deg")?.extract()?,
        incidence_p_return: model.getattr("incidence_p_return")?.extract()?,
    };
    Ok(PyLidar {
        lidar: Lidar::new(pattern, returns, seed, next, lens_height),
    })
}

#[pyclass(name = "Lidar", module = "sim2_ray_scene")]
struct PyLidar {
    lidar: Lidar,
}

#[pymethods]
impl PyLidar {
    /// A spinning fan (AiryPattern): beam elevations and azimuth offsets (radians) and steps a turn.
    #[staticmethod]
    fn spinning(
        elevation: Vec<f64>,
        azimuth_offset: Vec<f64>,
        azimuth_steps: u64,
        firing: Firing<'_>,
    ) -> PyResult<PyLidar> {
        if elevation.len() != azimuth_offset.len() || elevation.is_empty() {
            return Err(PyValueError::new_err(
                "each beam needs an elevation and an azimuth offset",
            ));
        }
        let pattern = Pattern::Spinning {
            elevation,
            azimuth_offset,
            azimuth_steps,
        };
        lidar_of(pattern, firing)
    }

    /// A harmonic rosette (Mid360Pattern): its point rate and channels, its fast and slow rotations' frequency and order, and its terms (each one's fast and slow power and folded complex coefficients, channels x 3).
    #[staticmethod]
    fn harmonic(
        point_rate: f64,
        channels: usize,
        fast: (f64, usize),
        slow: (f64, usize),
        terms: (Vec<usize>, Vec<usize>, PyReadonlyArray2<'_, Complex64>),
        firing: Firing<'_>,
    ) -> PyResult<PyLidar> {
        let ((freq_fast, order_fast), (freq_slow, order_slow)) = (fast, slow);
        let (m_idx, q_idx, folded) = terms;
        let folded: Vec<Vec<(f64, f64)>> = folded
            .as_array()
            .rows()
            .into_iter()
            .map(|row| row.iter().map(|c| (c.re, c.im)).collect())
            .collect();
        if m_idx.len() != folded.len() || q_idx.len() != folded.len() {
            return Err(PyValueError::new_err(
                "each term needs its fast and slow power",
            ));
        }
        let axes = Vec3::default().len();
        if folded.iter().any(|term| term.len() != channels * axes)
            || m_idx.iter().any(|&m| m > order_fast)
            || q_idx.iter().any(|&q| q > 2 * order_slow)
        {
            return Err(PyValueError::new_err(
                "the terms do not fit the channels and orders",
            ));
        }
        let pattern = Pattern::Harmonic {
            point_rate,
            channels,
            freq_fast,
            freq_slow,
            order_fast,
            order_slow,
            m_idx,
            q_idx,
            folded,
        };
        lidar_of(pattern, firing)
    }

    /// The global index of the next point the pattern fires.
    #[getter]
    fn next(&self) -> u64 {
        self.lidar.next
    }

    /// Every keep_every-th of the pattern's next n points cast into `scene` posed by `poses`, from the sensor's world position and world_from_sensor rotation, as (n, 3) float32 sensor-frame returns.
    fn sweep<'py>(
        &mut self,
        py: Python<'py>,
        scene: PyRef<'py, PyScene>,
        sensor: ([f64; 3], PyReadonlyArray2<'py, f64>),
        n: usize,
        keep_every: usize,
        poses: PoseArrays<'py>,
    ) -> PyResult<Bound<'py, PyArray2<f32>>> {
        if keep_every == 0 {
            return Err(PyValueError::new_err("keep_every must be at least 1"));
        }
        let (origin, world_from_sensor) = sensor;
        let rotation: [Vec3; 3] = rows(&world_from_sensor, "world_from_sensor")?
            .try_into()
            .map_err(|_| PyValueError::new_err("world_from_sensor must be 3 x 3"))?;
        let rotation: Mat3 = rotation.concat().try_into().expect("3 x 3");
        let poses = OwnedPoses::new(&scene.scene, &poses)?;
        let (lidar, scene) = (&mut self.lidar, &scene.scene);
        let points = py
            .allow_threads(|| lidar.sweep(scene, &poses.view(), origin, &rotation, n, keep_every));
        let count = points.len();
        let flat: Vec<f32> = points.into_iter().flatten().collect();
        Ok(Array2::from_shape_vec((count, 3), flat)
            .expect("3 per point")
            .into_pyarray(py))
    }
}

#[pymodule]
fn sim2_ray_scene(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_class::<PyScene>()?;
    module.add_class::<PyLidar>()?;
    Ok(())
}
