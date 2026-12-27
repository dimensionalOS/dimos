# Unitree Go2 in dimOS

The [Go2 connection](/packages/dimos-unitree/python/dimos/robot/unitree/go2/connection.py) streams camera and LiDAR data over WebRTC. The [navigation blueprints](/packages/dimos-unitree/python/dimos/robot/unitree/go2/blueprints/smart/unitree_go2.py) add 3D mapping and path planning without ROS.

- **No robot:** [Replay a recorded session or run MuJoCo](https://docs.dimensional.org/platforms/quadruped/go2/simulation/).
- **Live mapping:** [Set up the Go2](https://docs.dimensional.org/platforms/quadruped/go2/setup/) first. Use `unitree-go2` to map in real time or `unitree-go2-map` to [save a map and relocalize on the next run](https://docs.dimensional.org/capabilities/navigation/go2/).
- **Agent tools:** `unitree-go2-agentic` exposes [skills over MCP](https://docs.dimensional.org/capabilities/agents/#mcp). See the [Go2 guide](https://docs.dimensional.org/platforms/quadruped/go2/) for other blueprints.
