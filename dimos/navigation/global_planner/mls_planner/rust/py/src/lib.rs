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

use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray2, PyReadonlyArray2, PyUntypedArrayMethods};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use validator::Validate;

use dimos_mls_planner::mls_planner::{Config, Planner, RegionBounds};
use dimos_mls_planner::reform::{
    decode_loop_closure_event, decode_pose_graph, record_cloud, ReformParams, ReformState,
    LOOP_EVENT_FIELDS, POSE_GRAPH_FIELDS,
};
use dimos_mls_planner::voxel::{surface_point_xyz, VoxelKey};
use pyo3::types::PyDict;

#[pyclass]
pub struct MLSPlanner {
    config: Config,
    planner: Planner,
    voxel_times: bool,
    reform: ReformState,
}

/// Extract a (N, 3) float32 numpy array into xyz tuples, dropping any row with
/// a non-finite coordinate.
fn extract_points(points: &Bound<'_, PyAny>) -> PyResult<Vec<(f32, f32, f32)>> {
    let points: PyReadonlyArray2<'_, f32> = points
        .extract()
        .map_err(|_| PyValueError::new_err("points must be a (N, 3) float32 numpy array"))?;
    let shape = points.shape();
    if shape[1] != 3 {
        return Err(PyValueError::new_err(format!(
            "points must be (N, 3) float32, got shape {:?}",
            shape
        )));
    }
    let arr = points.as_array();
    let n = shape[0];
    Ok((0..n)
        .filter_map(|i| {
            let x = arr[[i, 0]];
            let y = arr[[i, 1]];
            let z = arr[[i, 2]];
            (x.is_finite() && y.is_finite() && z.is_finite()).then_some((x, y, z))
        })
        .collect())
}

fn check_records(records: &[u8], size: usize) -> PyResult<()> {
    if !records.len().is_multiple_of(size) {
        return Err(PyValueError::new_err(format!(
            "{} bytes is not a whole number of {size}-byte records",
            records.len()
        )));
    }
    Ok(())
}

#[pymethods]
impl MLSPlanner {
    #[new]
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (
        *,
        voxel_size,
        robot_height,
        max_overhead_m = 2.0,
        surface_closing_radius = 0.3,
        node_spacing_m = 1.0,
        wall_clearance_m = 0.1,
        wall_buffer_m = 0.75,
        wall_buffer_weight = 100.0,
        step_threshold_m = 0.16,
        step_penalty_weight = 4.0,
        worker_threads = 4,
        voxel_times = false,
    ))]
    fn new(
        voxel_size: f32,
        robot_height: f32,
        max_overhead_m: f32,
        surface_closing_radius: f32,
        node_spacing_m: f32,
        wall_clearance_m: f32,
        wall_buffer_m: f32,
        wall_buffer_weight: f32,
        step_threshold_m: f32,
        step_penalty_weight: f32,
        worker_threads: u32,
        voxel_times: bool,
    ) -> PyResult<Self> {
        let config = Config {
            world_frame: String::new(),
            base_frame: String::new(),
            voxel_size,
            robot_height,
            // Unused here. Only the binary's replan loop projects the start.
            start_z_offset_m: 0.0,
            max_overhead_m,
            surface_closing_radius,
            node_spacing_m,
            wall_clearance_m,
            wall_buffer_m,
            wall_buffer_weight,
            step_threshold_m,
            step_penalty_weight,
            // Unused here. Only the binary's replan loop reads the goal tolerances and timeouts.
            goal_tolerance: 1.0,
            goal_z_tolerance: 1.0,
            goal_yaw_tolerance: 1.0,
            blocked_timeout_s: 0.0,
            progress_timeout_s: 0.0,
            progress_min_m: 1.0,
            // Unused here. Only the binary's worker publishes viz artifacts.
            viz_publish_hz: 1.0,
            viz_cell_m: 4.0,
            viz_sweep_cells: 0,
            worker_threads,
        };
        config
            .validate()
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let mut planner = Planner::new(config.worker_threads);
        if voxel_times {
            planner.track_voxel_times();
        }
        Ok(Self {
            planner,
            config,
            voxel_times,
            reform: ReformState::default(),
        })
    }

    /// `stamp` (s) is when the points were seen, kept per voxel with voxel_times.
    #[pyo3(signature = (points, stamp = None))]
    fn update_global_map(
        &mut self,
        py: Python<'_>,
        points: &Bound<'_, PyAny>,
        stamp: Option<f64>,
    ) -> PyResult<()> {
        let pts = extract_points(points)?;
        if let Some(t) = stamp {
            self.planner.set_clock(t);
        }
        let config = &self.config;
        let planner = &mut self.planner;
        py.allow_threads(move || planner.update_global_map(&pts, config));
        Ok(())
    }

    #[pyo3(signature = (points, origin, radius, z_min, z_max, sensor_z, stamp = None))]
    #[allow(clippy::too_many_arguments)]
    fn update_region(
        &mut self,
        py: Python<'_>,
        points: &Bound<'_, PyAny>,
        origin: (f32, f32),
        radius: f32,
        z_min: f32,
        z_max: f32,
        sensor_z: f32,
        stamp: Option<f64>,
    ) -> PyResult<()> {
        let pts = extract_points(points)?;
        if let Some(t) = stamp {
            self.planner.set_clock(t);
        }
        let bounds = RegionBounds {
            origin_x: origin.0,
            origin_y: origin.1,
            radius,
            z_min,
            z_max,
        }
        .capped_at(sensor_z, self.config.max_overhead_m);
        let config = &self.config;
        let planner = &mut self.planner;
        py.allow_threads(|| planner.update_region(&pts, &bounds, config));
        Ok(())
    }

    /// Apply one region of a seeded map. Its bounds are the premap's own, so
    /// no sensor ceiling applies.
    #[pyo3(signature = (points, origin, radius, z_min, z_max))]
    fn update_seed_region(
        &mut self,
        py: Python<'_>,
        points: &Bound<'_, PyAny>,
        origin: (f32, f32),
        radius: f32,
        z_min: f32,
        z_max: f32,
    ) -> PyResult<()> {
        let pts = extract_points(points)?;
        let bounds = RegionBounds {
            origin_x: origin.0,
            origin_y: origin.1,
            radius,
            z_min,
            z_max,
        };
        let config = &self.config;
        let planner = &mut self.planner;
        py.allow_threads(|| planner.update_seed_region(&pts, &bounds, config));
        Ok(())
    }

    fn surface_map<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f32>> {
        let voxel_size = self.config.voxel_size;
        let surface: Vec<VoxelKey> = self.planner.placed_surface(voxel_size).collect();
        let positions: Vec<f32> = py.allow_threads(|| {
            let mut out: Vec<f32> = Vec::with_capacity(surface.len() * 3);
            for (ix, iy, iz) in surface {
                let (x, y, z) = surface_point_xyz(ix, iy, iz, voxel_size);
                out.push(x);
                out.push(y);
                out.push(z);
            }
            out
        });
        let n = positions.len() / 3;
        Array2::from_shape_vec((n, 3), positions)
            .expect("3 elements pushed per cell")
            .into_pyarray(py)
    }

    /// Surface cells as (M, 4) float32 rows of x, y, z, clearance, where
    /// clearance is the distance to the nearest untraversable edge.
    fn surface_clearance_map<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f32>> {
        let voxel_size = self.config.voxel_size;
        let cells = self.planner.surface_clearance();
        let values: Vec<f32> = py.allow_threads(|| {
            let mut out: Vec<f32> = Vec::with_capacity(cells.len() * 4);
            for ((ix, iy, iz), clearance) in cells {
                let (x, y, z) = surface_point_xyz(ix, iy, iz, voxel_size);
                out.push(x);
                out.push(y);
                out.push(z);
                out.push(clearance);
            }
            out
        });
        let n = values.len() / 4;
        Array2::from_shape_vec((n, 4), values)
            .expect("4 elements pushed per cell")
            .into_pyarray(py)
    }

    fn nodes<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f32>> {
        let graph = self.planner.graph();
        let positions: Vec<f32> = py.allow_threads(|| {
            let mut out: Vec<f32> = Vec::with_capacity(graph.nodes.len() * 3);
            for n in graph.nodes.iter() {
                out.push(n.pos.0);
                out.push(n.pos.1);
                out.push(n.pos.2);
            }
            out
        });
        let n = positions.len() / 3;
        Array2::from_shape_vec((n, 3), positions)
            .expect("3 elements pushed per node")
            .into_pyarray(py)
    }

    /// Each row is `[x0, y0, z0, x1, y1, z1, cost]`.
    fn node_edges<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f32>> {
        let voxel_size = self.config.voxel_size;
        let planner = &self.planner;
        let values: Vec<f32> = py.allow_threads(|| {
            let segments = planner.edge_segments();
            let mut out: Vec<f32> = Vec::with_capacity(segments.len() * 7);
            for (a, b, cost) in segments {
                let pa = surface_point_xyz(a.0, a.1, a.2, voxel_size);
                let pb = surface_point_xyz(b.0, b.1, b.2, voxel_size);
                out.extend_from_slice(&[pa.0, pa.1, pa.2, pb.0, pb.1, pb.2, cost]);
            }
            out
        });
        let n = values.len() / 7;
        Array2::from_shape_vec((n, 7), values)
            .expect("7 elements pushed per segment")
            .into_pyarray(py)
    }

    /// Returns `(W, 3)` float32 waypoints or `None` if no full path exists.
    fn plan<'py>(
        &mut self,
        py: Python<'py>,
        start: (f32, f32, f32),
        goal: (f32, f32, f32),
    ) -> Option<Bound<'py, PyArray2<f32>>> {
        let config = &self.config;
        let planner = &mut self.planner;
        let waypoints = py.allow_threads(|| {
            planner.rebin_for_plan(start, goal, config);
            planner.plan(start, goal, config)
        })?;
        let mut flat: Vec<f32> = Vec::with_capacity(waypoints.len() * 3);
        for (x, y, z) in waypoints {
            flat.push(x);
            flat.push(y);
            flat.push(z);
        }
        let n = flat.len() / 3;
        Some(
            Array2::from_shape_vec((n, 3), flat)
                .expect("3 elements pushed per waypoint")
                .into_pyarray(py),
        )
    }

    /// As the module replans: re-key along the route a warp moved, then plan. `(W, 3)`, empty when no full route exists.
    fn replan<'py>(
        &mut self,
        py: Python<'py>,
        start: (f32, f32, f32),
        goal: (f32, f32, f32),
    ) -> Bound<'py, PyArray2<f32>> {
        let config = &self.config;
        let planner = &mut self.planner;
        let waypoints = py.allow_threads(|| planner.replan(start, goal, config));
        let flat: Vec<f32> = waypoints.iter().flat_map(|&(x, y, z)| [x, y, z]).collect();
        Array2::from_shape_vec((waypoints.len(), 3), flat)
            .expect("3 elements pushed per waypoint")
            .into_pyarray(py)
    }

    /// Whether each leg of `waypoints` (W, 3) walks over traversable surface (the planner's chord check).
    fn legs_traversable(&self, waypoints: &Bound<'_, PyAny>) -> PyResult<Vec<bool>> {
        let pts = extract_points(waypoints)?;
        Ok(self.planner.legs_traversable(&pts, &self.config))
    }

    fn voxel_count(&self) -> usize {
        self.planner.voxel_count()
    }

    /// Accumulated occupied voxel centers as (N, 3) float32, for visualization.
    fn voxel_map<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f32>> {
        let vs = self.config.voxel_size;
        let half = vs * 0.5;
        let keys: Vec<(i32, i32, i32)> = self.planner.placed_voxels(vs).collect();
        let positions: Vec<f32> = py.allow_threads(|| {
            let mut out: Vec<f32> = Vec::with_capacity(keys.len() * 3);
            for (kx, ky, kz) in keys {
                out.push(kx as f32 * vs + half);
                out.push(ky as f32 * vs + half);
                out.push(kz as f32 * vs + half);
            }
            out
        });
        let n = positions.len() / 3;
        Array2::from_shape_vec((n, 3), positions)
            .expect("3 elements pushed per voxel")
            .into_pyarray(py)
    }

    fn clear(&mut self) {
        self.planner = Planner::new(self.config.worker_threads);
        if self.voxel_times {
            self.planner.track_voxel_times();
        }
        self.reform = ReformState::default();
    }

    /// Take keyframes from raw pose_graph records (40 bytes each). Keyframes
    /// already known keep the pose the map holds them at.
    fn add_keyframes(&mut self, records: Vec<u8>) -> PyResult<usize> {
        check_records(&records, 40)?;
        let msg = record_cloud(POSE_GRAPH_FIELDS, records);
        let records = decode_pose_graph(&msg).map_err(|e| PyValueError::new_err(e.0))?;
        self.reform.add_keyframes(&records);
        Ok(self.reform.len())
    }

    /// Warp the planner through raw loop_closure_event records (68 bytes
    /// each). `held` points warp along and come back in the result. Returns
    /// None when no keyframe moved past min_shift_m, else a dict of what the
    /// warp did and cost.
    #[pyo3(signature = (records, held = Vec::new(), blend_sigma_m = 0.0, blend_time_sigma_s = 0.0, min_shift_m = 0.04, thin_cell_m = 0.0))]
    #[allow(clippy::too_many_arguments)]
    fn apply_loop_closure<'py>(
        &mut self,
        py: Python<'py>,
        records: Vec<u8>,
        held: Vec<(f32, f32, f32)>,
        blend_sigma_m: f64,
        blend_time_sigma_s: f64,
        min_shift_m: f64,
        thin_cell_m: f64,
    ) -> PyResult<Option<Bound<'py, PyDict>>> {
        check_records(&records, 68)?;
        let msg = record_cloud(LOOP_EVENT_FIELDS, records);
        let moved = decode_loop_closure_event(&msg).map_err(|e| PyValueError::new_err(e.0))?;
        let params = ReformParams {
            blend_sigma_m,
            blend_time_sigma_s,
            min_shift_m,
            thin_cell_m,
        };
        let started = std::time::Instant::now();
        let Some(warp) = self.reform.closure(&moved, &params) else {
            return Ok(None);
        };
        let build_ms = started.elapsed().as_secs_f64() * 1e3;
        let mut held = held;
        let config = &self.config;
        let planner = &mut self.planner;
        let report = py.allow_threads(|| planner.apply_warp(&warp, &mut held, config));
        let out = PyDict::new(py);
        out.set_item("build_ms", build_ms)?;
        out.set_item("warp_ms", report.warp_ms)?;
        out.set_item("move_ms", report.move_ms)?;
        out.set_item("voxels_warped", report.voxels_warped)?;
        out.set_item("cells_warped", report.cells_warped)?;
        out.set_item("nodes", report.nodes)?;
        out.set_item("keyframes", warp.keyframes())?;
        out.set_item("keyframes_moved", warp.moved_keyframes())?;
        out.set_item("keyframes_blended", warp.blended_keyframes())?;
        out.set_item("sigma", warp.sigma())?;
        out.set_item("time_sigma", warp.time_sigma())?;
        out.set_item("held", held)?;
        Ok(Some(out))
    }

    fn __repr__(&self) -> String {
        let graph = self.planner.graph();
        format!(
            "MLSPlanner(voxel_size={}, surface_cells={}, nodes={}, edges={})",
            self.config.voxel_size,
            self.planner.surface().count(),
            graph.nodes.len(),
            graph.node_edges.len(),
        )
    }
}

#[pymodule(name = "dimos_mls_planner")]
fn dimos_mls_planner_py(m: &Bound<'_, PyModule>) -> PyResult<()> {
    // Log planner tracing to stderr. Defaults to warn, override with RUST_LOG.
    let filter = tracing_subscriber::EnvFilter::try_from_default_env()
        .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("dimos_mls_planner=warn"));
    let _ = tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_writer(std::io::stderr)
        .try_init();
    m.add_class::<MLSPlanner>()?;
    Ok(())
}
