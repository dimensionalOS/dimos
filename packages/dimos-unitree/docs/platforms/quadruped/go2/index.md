# Unitree Go2

Use dimOS to map and navigate on a Unitree Go2 without ROS. The `unitree-go2-agentic` blueprint connects an LLM to Python skills over MCP.

New to robotics on Apple Silicon? [Read a Go2 camera frame from a recording](/docs/installation/osx.md#read-a-go2-camera-frame) without a robot.

[Try the agent in MuJoCo](/docs/quickstart.md#llm-agent) or [connect to a running stack from Python](/packages/dimos-core/docs/usage/python-api.md#remote-mode).

- [Setup your Dog](/packages/dimos-unitree/docs/platforms/quadruped/go2/setup.md): requirements, install, connecting to your Go2, and agentic control
- [Simulation](/packages/dimos-unitree/docs/platforms/quadruped/go2/simulation.md): try it with no hardware via replay or MuJoCo
- [Mapping & Navigation](/packages/dimos-navigation/docs/capabilities/navigation/index.md): live nav, premap recording, and relocalization
- [Walk a simulated Go2 with your own Python agent](/packages/dimos-unitree/docs/platforms/quadruped/go2/python-agent.md) and describe the camera view with Ollama

## Available Blueprints

| Blueprint | Description |
|-----------|-------------|
| `dimos run unitree-go2-basic` | Connection + visualization (no navigation) |
| `dimos run unitree-go2` | Full navigation stack |
| `dimos run unitree-go2-agentic` | Navigation + LLM agent + MCP tool access ([Python blueprint](/packages/dimos-unitree/python/dimos/robot/unitree/go2/blueprints/agentic/unitree_go2_agentic.py)) |
| `dimos run unitree-go2-agentic-ollama` | Agent with local Ollama models |
| `dimos run unitree-go2-spatial` | Navigation + spatial memory |
| `dimos run unitree-go2-detection` | Navigation + object detection |
| `dimos --record run unitree-go2` | Navigation + record every stream to `recordings/<run-id>/memory.db` ([Recording](/packages/dimos-core/docs/usage/recording.md)) |
| `dimos run unitree-go2-memory` | Navigation + record `lidar`, `odom`, `color_image` and `camera_info` to SQLite (disabled during replay) |
| `dimos --record run unitree-go2-joystick-record` | Teleop from the local keyboard window + record `joystick`, `cmd_vel` and every sensor; no mapper, viewer capped at 2 GB |
| `dimos run unitree-go2 --map-file=<map>` | Navigation on a saved map (`<map>.map.db`) |
| `dimos run unitree-go2-map` | Navigation on a map that every run extends and saves back (`map_go2`) |

## Deep Dive

- [Give a coding agent a simulated Go2 camera over MCP](/packages/dimos-agents/docs/capabilities/agents/robot-camera.md) and test a Python vision skill
- [Navigation overview](/packages/dimos-navigation/docs/capabilities/navigation/index.md): live mapping vs premap relocalization
- [Navigation stack](/packages/dimos-navigation/docs/capabilities/navigation/deep_dive.md): column-carving voxel mapping, costmap generation, A* planning
- [Mapping and relocalization](/packages/dimos-navigation/docs/capabilities/navigation/go2/index.md): permanent map, relocalizing on a saved map
- [Visualization](/packages/dimos-visualization/docs/usage/visualization.md): Rerun, performance tuning
- [Data Streams](/packages/dimos-core/docs/usage/data_streams/index.md): RxPY streams, backpressure, quality filtering
- [Transports](/packages/dimos-core/docs/usage/transports/index.md): Zenoh, LCM, DDS
- [Blueprints](/packages/dimos-core/docs/usage/blueprints.md): composing modules
