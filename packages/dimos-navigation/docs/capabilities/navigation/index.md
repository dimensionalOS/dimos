# Navigation Overview

The Go2 navigation stack uses a simple **column-carving voxel map** strategy: each new LiDAR frame replaces the corresponding region of the global map entirely, ensuring the map always reflects the latest observations. Map live as you drive, or return to a known space using a saved premap and relocalization.

![Live Go2 navigation in Rerun](assets/noros_nav.gif)

## go2

| Workflow                    | When to use                                                            | Blueprint                    | Docs                                                               |
|-----------------------------|------------------------------------------------------------------------|------------------------------|--------------------------------------------------------------------|
| **Live mapping**            | Explore a new space, closing loops live to correct drift               | `unitree-go2`                | [Navigation deep dive](/packages/dimos-navigation/docs/capabilities/navigation/deep_dive.md) |
| **Permanent map**           | Return to a known space, relocalize and keep the map up to date        | `unitree-go2-map`            | [Go2 mapping and relocalization](/packages/dimos-navigation/docs/capabilities/navigation/go2/index.md) |

`unitree-go2` closes loops live with pose-graph optimization (PGO). `unitree-go2-map` also keeps a map across runs, relocalizing against it and saving what it learns.

For hardware setup, simulation, and the full blueprint list, see the [Go2 platform guide](/packages/dimos-unitree/docs/platforms/quadruped/go2/index.md).

## Generic

| Workflow                 | When to use                                                            | Blueprint     | Docs                                                |
|--------------------------|------------------------------------------------------------------------|---------------|-----------------------------------------------------|
| **Simulation, no robot** | Run the raycaster and planner against a photoreal scan of a real house | `habitat-nav` | [Habitat](/packages/dimos-navigation/docs/capabilities/navigation/habitat.md) |
| **Livox Mid-360** | Build a 3D map from a PCAP file or a live sensor without ROS | `mid360-pointlio-ray-trace` | [Ray tracing](/packages/dimos-navigation/docs/capabilities/navigation/ray_tracing.md) |

## Unitree G1

| Workflow             | When to use                                         | Blueprint    | Docs                                                                             |
|----------------------|-----------------------------------------------------|--------------|----------------------------------------------------------------------------------|
| **LiDAR navigation** | Navigate on a map built live from the Mid-360 LiDAR | `unitree-g1` | [G1 platform guide](/packages/dimos-unitree/docs/platforms/humanoid/g1/index.md) |

Without `--simulation`, `unitree-g1` combines Point-LIO odometry from the Mid-360, a ray-traced voxel map, a height-based costmap, and a replanning A* planner. With `--simulation mujoco` it loads the `unitree-g1-groot-wbc` stack instead.

## Galaxea R1 Pro

| Workflow          | When to use                                                               | Blueprint   |
|-------------------|---------------------------------------------------------------------------|-------------|
| **3D navigation** | Navigate on a map built live from the Mid-360 LiDAR and head-camera depth | `r1pro-nav` |

`r1pro-nav` cuts the robot's own body out of the LiDAR and head-depth clouds and fuses both into one ray-traced voxel map on Point-LIO odometry. It uses the MLS planner with a holonomic controller.
