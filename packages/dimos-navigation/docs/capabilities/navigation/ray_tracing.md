# Build a 3D map with a Livox Mid-360 and ray tracing

<a id="ray-tracing-mapping"></a>

Use a Mid-360 PCAP file or a live sensor to build a map without ROS. Point-LIO estimates motion from LiDAR and IMU data to align successive scans.

Tracing a ray from the sensor to each point can clear previously occupied voxels as objects move. The [mapping blueprint](/packages/dimos-robots/python/dimos/robot/assembly/blueprints/mid360_pointlio_map.py) keeps the map in memory in the `odom` frame. It does not close loops or save a map for the next run.

## How to run

With dimOS 0.0.16.post1, use the `base` extra during [installation](/docs/installation/index.md). It includes Rerun, which this blueprint selects there. On `main` the blueprint uses the configured viewer. Review [Rerun network exposure](/packages/dimos-visualization/docs/usage/visualization.md#network-exposure) before running it.

Inspect the driver options without starting the stack.

```bash
dimos run mid360-pointlio-ray-trace --help
```

The [driver](/packages/dimos-hardware/python/dimos/hardware/sensors/lidar/livox/module.py), [Point-LIO](/packages/dimos-hardware/python/dimos/hardware/sensors/lidar/pointlio/module.py) and mapper are native modules.

- **dimOS 0.0.16.post1** ignores `DIMOS_NATIVE_DIR`. When installed from a wheel, dimOS [clones its source](https://github.com/dimensionalOS/dimos/blob/v0.0.16.post1/dimos/utils/data.py#L85-L140) on first use if needed. It uses Nix to [build missing executables](/packages/dimos-core/docs/usage/native_modules.md#auto-building).
- **On `main`**, if you have the [prebuilt binaries](/packages/dimos-core/docs/usage/native_modules.md#prebuilt-binaries-in-an-installation), set `DIMOS_NATIVE_DIR` to the directory containing the `mid360_native`, `pointlio_native` and `voxel_ray_tracing` folders. Otherwise leave it unset and use Nix to build from source.

To try it without hardware, use a Mid-360 PCAP with both LiDAR and IMU packets. For a sample, see the [`get_data`](/docs/development/large_file_management.md) call for `mid360_shake_stairs.pcap` in the driver test for [main](/packages/dimos-hardware/python/dimos/hardware/sensors/lidar/livox/test_e2e.py) or [0.0.16.post1](https://github.com/dimensionalOS/dimos/blob/v0.0.16.post1/dimos/hardware/sensors/lidar/livox/test_e2e.py).

Pass the absolute path to the capture. This example reads `mid360.pcap` from the current directory.

```bash skip
dimos run mid360-pointlio-ray-trace --mid360.pcap "$PWD/mid360.pcap"
```

For live input, replace the PCAP option and path with `--mid360.lidar-ip` followed by the sensor's IP address. The driver selects a local interface on the same subnet. Use `--mid360.host-ip` to select one explicitly.

With either input, look for Point-LIO's `odometry` and `tf` (`odom` to `mid360_link`). The mapper publishes the accumulated point cloud on `global_map` and a smaller cloud around the sensor on `local_map`.

## Livox Mid-360 mapping and replay

- `mid360-pointlio` publishes odometry, transforms and sensor-frame scans without the ray tracer.
- `mid360-pointlio-replay` runs odometry on the file named by `DIMOS_MID360_PCAP`. It does not build the voxel map shown above.
- `mid360-pointlio-voxels` accumulates points without ray tracing.

## Input/Output

### Inputs

| Stream  | Description                             |
|---------|-----------------------------------------|
| `lidar` | Lidar scans in sensor frame.            |
| `tf`    | Transform tree to register lidar scans. |

### Outputs

| Stream       | Description                                                                                                                                                           |
|--------------|-----------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| `global_map` | Full point cloud of the global map.                                                                                                                                   |
| `local_map`  | Cylindrical subsection of the global map with height of the 5th to 95th percentile z coordinate and radius of the 95th percentile xy distance from the sensor origin. |

Most downstream consumers can be built to use the `local_map`, allowing for incremental work only on parts of the map that possibly have changed.

## Voxel representation

Each voxel contains the following data:

| Field          | Description                                                                                                                                                                                     |
|----------------|-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| `health`       | Occupancy score. Each lidar scan with a point in this voxel increments health and each scan that traces through it decrements health. Only voxels with positive health are considered occupied. |
| `support`      | Number of healthy neighbors.                                                                                                                                                                    |
| `num_pts`      | Count of actual lidar hits binned to this voxel.                                                                                                                                                |
| `sum`          | Sum of all lidar points landing in this voxel, relative to the center of the voxel.                                                                                                             |
| `m2`           | Sum of the outer products of the points. Used for point covariance and normal fitting.                                                                                                          |
| `normal`       | The latest normal vector fit from the points binned to this voxel and its neighbors.                                                                                                            |
| `next_fit_pts` | The number of points required before the normal vector will be refit on this voxel.                                                                                                             |
| `fine`         | A bitmask representing which micro-voxels are occupied.                                                                                                                                         |

## Configuration

Depending on your requirements, you may want to tune the behavior of the ray tracer. Responsiveness, surface quality, and false positives/negatives can all be adjusted through the configuration.

The following config values are available:

### Map resolution

| Field          | Description                                                                                    |
|----------------|------------------------------------------------------------------------------------------------|
| `voxel_size`   | The size of voxels, in m.                                                                      |
| `fine_divisor` | How many micro-voxels per edge in each voxel. Example: 3 results in 27 micro-voxels per voxel. |

### Clearing properties

| Field          | Description                                                                                                                                                 |
|----------------|-------------------------------------------------------------------------------------------------------------------------------------------------------------|
| `min_health`   | Minimum health of a voxel before it is deleted. Voxels spawn one above this health.                                                                         |
| `max_health`   | Maximum health of a voxel before it stops accumulating health.                                                                                              |
| `shadow_depth` | How far to continue tracing rays past their points, in m. Helps clear objects following or moving toward the sensor.                                        |
| `grace_depth`  | Voxels within this distance from points, in m, are spared from clearing. Helps with voxel clipping on floors and surfaces.                                  |
| `graze_cos`    | Spare voxels when the absolute value of the ray dot normal is below this value. Higher values clear only direct hits, lower values also clear grazing hits. |

### Performance

| Field           | Description                                                                                              |
|-----------------|----------------------------------------------------------------------------------------------------------|
| `max_range`     | Maximum distance each ray will be traced, in m. Points beyond it are ignored. Used to limit computation. |
| `ray_subsample` | Trace every Nth ray. Used to limit computation.                                                          |
