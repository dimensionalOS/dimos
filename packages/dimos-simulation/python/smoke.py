# Copyright 2026-2027 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Smoke test of an installed dimos-simulation.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

import mujoco

from dimos.simulation.scenes.procedural import generate
from dimos.simulation.sim_world.world import scene_model

STEPS = 10

if __name__ == "__main__":
    scene = generate("room", seed=1)
    # A ball above the floor stands in for a robot. No window opens.
    robot = mujoco.MjSpec()
    ball = robot.worldbody.add_body()
    ball.name = "ball"
    ball.pos = (scene.start[0], scene.start[1], scene.start[2] + 1.0)
    ball.add_freejoint()
    geom = ball.add_geom()
    geom.type = mujoco.mjtGeom.mjGEOM_SPHERE
    geom.size = (0.1, 0.0, 0.0)

    model = scene_model(scene, robot)
    data = mujoco.MjData(model)
    start = float(data.qpos[2])
    for _ in range(STEPS):
        mujoco.mj_step(model, data)
    fallen = start - float(data.qpos[2])
    print(f"{len(scene.boxes)} boxes, {STEPS} steps, the ball fell {fallen * 1000:.2f} mm")
    assert model.ngeom == len(scene.boxes) + 1
    assert abs(data.time - STEPS * model.opt.timestep) < 1e-9
    assert fallen > 0
