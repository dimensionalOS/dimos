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

//! The Python extension module sim2_gpu_ray_scene: Scene (sim2_ray_scene.Scene's constructor and cast, on the GPU) and its Lidar's sweep.

use std::sync::{Arc, Mutex};

use numpy::ndarray::Array2;
use numpy::{
    IntoPyArray, PyArray1, PyArray2, PyReadonlyArray1, PyReadonlyArray2, PyUntypedArrayMethods,
};
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use crate::scene::{self, Lidar, Options, Poses, Returns, Scene, SceneDescription, Sweep};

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

/// Each body's, plane's and rounded geom's world position (n, 3) and row-major rotation (n, 9).
type PoseArrays<'py> = (
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
    PyReadonlyArray2<'py, f64>,
);

fn poses(arrays: &PoseArrays<'_>) -> PyResult<Poses> {
    Ok(Poses {
        body_pos: rows(&arrays.0, "body positions")?,
        body_mat: rows(&arrays.1, "body rotations")?,
        plane_pos: rows(&arrays.2, "plane positions")?,
        plane_mat: rows(&arrays.3, "plane rotations")?,
        rounded_pos: rows(&arrays.4, "rounded geom positions")?,
        rounded_mat: rows(&arrays.5, "rounded geom rotations")?,
    })
}

fn failed(e: scene::Error) -> PyErr {
    PyRuntimeError::new_err(e.0)
}

/// Each ray's distance (-1 on a miss) and hit normal.
type Hits<'py> = (Bound<'py, PyArray1<f64>>, Bound<'py, PyArray2<f64>>);

#[pyclass(name = "Scene", module = "sim2_gpu_ray_scene", frozen)]
struct PyScene {
    scene: Arc<Mutex<Scene>>,
}

#[pymethods]
impl PyScene {
    /// sim2_ray_scene.Scene's arguments (static triangles, each moving body's triangles in its frame and their bounding radius, plane half sizes, rounded geoms' mjtGeom types, sizes and bounding radii), and the GPU work's tuning.
    #[new]
    #[pyo3(signature = (fixed, bodies, plane_sizes, rounded, *, workgroup_size, high_performance))]
    fn new(
        py: Python<'_>,
        fixed: (PyReadonlyArray2<'_, f32>, PyReadonlyArray2<'_, u32>),
        bodies: Vec<(PyReadonlyArray2<'_, f32>, PyReadonlyArray2<'_, u32>, f64)>,
        plane_sizes: PyReadonlyArray2<'_, f64>,
        rounded: (Vec<i32>, PyReadonlyArray2<'_, f64>, Vec<f64>),
        workgroup_size: u32,
        high_performance: bool,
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
        let description = SceneDescription {
            fixed: if fixed_faces.is_empty() {
                None
            } else {
                Some((rows::<3, f32>(&fixed.0, "static vertices")?, fixed_faces))
            },
            bodies: bodies
                .iter()
                .map(|(vertices, faces, _radius)| {
                    Ok((
                        rows::<3, f32>(vertices, "body vertices")?,
                        rows::<3, u32>(faces, "body faces")?,
                    ))
                })
                .collect::<PyResult<_>>()?,
            planes: rows::<3, f64>(&plane_sizes, "plane sizes")?,
            rounded: rounded_types
                .iter()
                .zip(rounded_sizes)
                .zip(rounded_radii)
                .map(|((kind, size), radius)| (*kind as u32, size, radius))
                .collect(),
        };
        let options = Options {
            workgroup_size,
            high_performance,
        };
        let scene = py
            .allow_threads(|| Scene::new(&description, &options))
            .map_err(failed)?;
        Ok(PyScene {
            scene: Arc::new(Mutex::new(scene)),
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
        let poses = self::poses(&poses)?;
        let scene = &self.scene;
        let hits = py
            .allow_threads(|| {
                scene
                    .lock()
                    .expect("scene lock")
                    .cast(&poses, origin, &directions, max_range)
            })
            .map_err(failed)?;
        let dist: Vec<f64> = hits.iter().map(|hit| hit.0).collect();
        let normals: Vec<f64> = hits.iter().flat_map(|hit| hit.1).collect();
        let normals = Array2::from_shape_vec((hits.len(), 3), normals).expect("3 per hit");
        Ok((dist.into_pyarray(py), normals.into_pyarray(py)))
    }

    /// A lidar on this scene: its turn's sensor-frame unit directions (steps * beams rows, step-major) and return model (a dict of ReturnModel's fields, or None for every hit returned as cast).
    fn lidar(
        &self,
        pattern: PyReadonlyArray2<'_, f64>,
        beams: u32,
        returns: Option<Bound<'_, PyDict>>,
    ) -> PyResult<PyLidar> {
        let pattern: Vec<[f32; 3]> = rows::<3, f64>(&pattern, "pattern")?
            .into_iter()
            .map(|d| d.map(|x| x as f32))
            .collect();
        let returns = match returns {
            None => None,
            Some(dict) => {
                let get = |key: &str| -> PyResult<Bound<'_, PyAny>> {
                    dict.get_item(key)?.ok_or_else(|| {
                        PyValueError::new_err(format!("the return model has no {key}"))
                    })
                };
                Some(Returns {
                    blind_range: get("blind_range")?.extract()?,
                    max_range: get("max_range")?.extract()?,
                    noise_floor_m: get("noise_floor_m")?.extract()?,
                    noise_per_m: get("noise_per_m")?.extract()?,
                    incidence_exponent: get("incidence_exponent")?.extract()?,
                    min_cos_incidence: get("min_cos_incidence")?.extract()?,
                    incidence_deg: get("incidence_deg")?.extract()?,
                    incidence_p_return: get("incidence_p_return")?.extract()?,
                })
            }
        };
        let scene = self.scene.lock().expect("scene lock");
        let lidar = Lidar::new(&scene, &pattern, beams, returns).map_err(failed)?;
        Ok(PyLidar {
            lidar,
            scene: self.scene.clone(),
        })
    }

    /// The bodies the scene moves.
    #[getter]
    fn body_count(&self) -> usize {
        self.scene.lock().expect("scene lock").body_count()
    }
}

#[pyclass(name = "Lidar", module = "sim2_gpu_ray_scene", frozen)]
struct PyLidar {
    lidar: Lidar,
    scene: Arc<Mutex<Scene>>,
}

/// One sweep, a dict with these keys: its kept steps' global indices, offsets (ns) and pose buckets, each bucket's sensor position (b, 3), rotation (b, 9) and scene poses, the random stream (seed, sequence, stamp), and sim2's extra range noise and range limits.
#[derive(FromPyObject)]
#[pyo3(from_item_all)]
struct SweepRequest<'py> {
    steps: PyReadonlyArray1<'py, u64>,
    offsets_ns: PyReadonlyArray1<'py, u32>,
    buckets: PyReadonlyArray1<'py, u32>,
    sensor_pos: PyReadonlyArray2<'py, f64>,
    sensor_mat: PyReadonlyArray2<'py, f64>,
    poses: Vec<PoseArrays<'py>>,
    seed: [u64; 3],
    range_std: f64,
    min_range: f64,
    max_range: f64,
}

#[pymethods]
impl PyLidar {
    #[getter]
    fn max_sweep_rays(&self) -> usize {
        self.scene.lock().expect("scene lock").max_sweep_rays()
    }

    /// One sweep's kept points as PointCloud2 data (POINT_FIELDS, POINT_STEP bytes each), from a SweepRequest dict.
    fn sweep<'py>(
        &self,
        py: Python<'py>,
        request: SweepRequest<'py>,
    ) -> PyResult<Bound<'py, PyBytes>> {
        let steps = request.steps.as_slice()?.to_vec();
        let offsets_ns = request.offsets_ns.as_slice()?.to_vec();
        let buckets = request.buckets.as_slice()?.to_vec();
        let sensor_pos = rows::<3, f64>(&request.sensor_pos, "sensor positions")?;
        let sensor_mat = rows::<9, f64>(&request.sensor_mat, "sensor rotations")?;
        let poses: Vec<Poses> = request
            .poses
            .iter()
            .map(self::poses)
            .collect::<PyResult<_>>()?;
        let request = Sweep {
            steps: &steps,
            offsets_ns: &offsets_ns,
            buckets: &buckets,
            sensor_pos: &sensor_pos,
            sensor_mat: &sensor_mat,
            poses: &poses,
            seed: request.seed,
            range_std: request.range_std,
            min_range: request.min_range,
            max_range: request.max_range,
        };
        let lidar = &self.lidar;
        let scene = &self.scene;
        let bytes = py
            .allow_threads(|| lidar.sweep(&mut scene.lock().expect("scene lock"), &request))
            .map_err(failed)?;
        Ok(PyBytes::new(py, &bytes))
    }
}

/// The GPU a scene would use, and its backend.
#[pyfunction]
#[pyo3(signature = (*, workgroup_size, high_performance))]
fn adapter(workgroup_size: u32, high_performance: bool) -> PyResult<String> {
    scene::adapter_info(&Options {
        workgroup_size,
        high_performance,
    })
    .map_err(failed)
}

#[pymodule]
fn sim2_gpu_ray_scene(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_class::<PyScene>()?;
    module.add_class::<PyLidar>()?;
    module.add_function(wrap_pyfunction!(adapter, module)?)?;
    module.add("POINT_STEP", scene::POINT_STEP)?;
    module.add("POINT_FIELDS", scene::POINT_FIELDS.to_vec())?;
    Ok(())
}
