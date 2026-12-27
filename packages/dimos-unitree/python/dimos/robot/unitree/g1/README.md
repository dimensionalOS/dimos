# Unitree G1 in dimOS

The [G1 blueprints](/packages/dimos-unitree/python/dimos/robot/unitree/g1/blueprints) include MuJoCo simulation and [WebXR arm teleoperation](/packages/dimos-unitree/python/dimos/robot/unitree/g1/blueprints/basic/unitree_g1_teleop.py) with episode recording.

- **Simulation:** run `dimos list` to check which blueprints your installation provides. With `--simulation`, select `unitree-g1-sim` if listed (0.0.16.post1) or `unitree-g1` on the current source checkout.
- **Physical G1 EDU:** start with the [hardware requirements and setup](https://docs.dimensional.org/platforms/humanoid/g1/). The `unitree-g1-teleop` blueprint maps Quest controllers to the arms, not to walking. Follow the guide’s safety checks before enabling output.
