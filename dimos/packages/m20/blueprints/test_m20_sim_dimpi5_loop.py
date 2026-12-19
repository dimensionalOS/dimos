# Copyright 2026 Dimensional Inc.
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

from dataclasses import replace

import pytest

from dimos.core.coordination.blueprints import config_defaults
from dimos.core.tf_module import TfModule
from dimos.hardware.hardware_module import HardwareModule

pytest.importorskip("pxr")
# The walk's map is a data archive, over the hosted runner's pull cap.
pytestmark = pytest.mark.self_hosted


@pytest.mark.parametrize("shapes", [0, 10, 100, 1000, "models"])
def test_the_m20_and_four_walkers_sit_on_the_walks_spawn_points_with_nav_driving_the_m20(
    shapes: int | str,
) -> None:
    from dimos.packages.m20.blueprints import m20_sim_dimpi5_loop as blueprints
    from dimos.packages.m20.modules.controller.sim import M20ControllerSim

    solid = getattr(blueprints, f"m20_sim_dimpi5_loop_{shapes}").solidify()
    atoms = [
        replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
        for atom in solid.active_blueprints
    ]
    HardwareModule.blueprint_checks(atoms)
    TfModule.blueprint_checks(atoms)
    names = {atom.name for atom in atoms}
    assert "robot/m20controllersim" in names
    assert {f"walker_{n}/pedestriansim" for n in range(4)} <= names
    # What the nav stack sends reaches the M20 from outside its namespace.
    (m20,) = (atom for atom in atoms if atom.module is M20ControllerSim)
    assert solid.remapping_map.get((m20.name, "cmd_vel"), "cmd_vel") == "cmd_vel"


@pytest.mark.parametrize("shapes", [0, 1000, "models"])
def test_the_walks_map_loads_with_its_spawn_points_and_a_walker_walks_its_route_over_it(
    shapes: int | str,
) -> None:
    """The map as MuJoCo builds it: its five spawn points, and a walker on the street's sloped ground getting to the end of its route at a walking pace."""
    import math

    import mujoco

    from dimos.packages.m20.blueprints.m20_sim_dimpi5_loop import WALKERS
    from dimos.packages.sim2.modules.pedestrian.module import SERVOS, PedestrianSimConfig
    from dimos.packages.sim2.protocols.drives import usd_drives
    from dimos.packages.sim2.protocols.environments import DIMPI5_LOOP, DIMPI5_LOOP_MODELS
    from dimos.packages.sim2.protocols.scene import scene_spawn_points
    from dimos.packages.sim2.protocols.sim import JointCommand, SimulatedRobot, compose_usds
    from dimos.packages.sim2_mujoco.modules.mujoco.backend import MujocoBackend
    from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSimConfig
    from dimos.utils.usd_utils.assets import resolve_usd_assets
    from dimos.utils.usd_utils.layers import usd_under_namespace

    environment = DIMPI5_LOOP_MODELS if shapes == "models" else DIMPI5_LOOP[shapes]
    scene = environment.usd()
    assert len(scene_spawn_points(scene.usd, scene.asset_root)) == 5
    mount, speed, route = WALKERS[0]
    spot = mount.frame
    walker = PedestrianSimConfig().usd
    world = compose_usds(
        [
            (resolve_usd_assets(scene.usd, str(environment.path.parent)), None),
            (usd_under_namespace(walker.usd, spot), spot),
        ]
    )
    pacing = {
        name: MujocoSimConfig.model_fields[name].default
        for name in ("speed", "max_burst_seconds", "resend_tolerance")
    }
    backend = MujocoBackend(world, [SimulatedRobot(spot, walker, free=False)], **pacing)
    model, data = backend.model, backend.data
    # Its servos driven straight down the route's line to its end at its pace, as the module commands them (its steering is the pedestrian tests').
    end = route[-1]
    heading = math.atan2(end[1], end[0])
    gains = tuple(usd_drives(walker.usd, walker.asset_root)[name][1] for name in SERVOS)
    velocity = (speed * math.cos(heading), speed * math.sin(heading), 0.0)
    data.joint(f"{spot}/yaw").qpos[0] = heading
    for _ in range(round(math.hypot(*end) / speed / model.opt.timestep)):
        backend.apply([JointCommand(spot, SERVOS, velocity=velocity, kp=(0.0,) * 3, kd=gains)])
        backend._apply_pending()
        mujoco.mj_step(model, data)
    x_servo, y_servo = data.joint(f"{spot}/{SERVOS[0]}"), data.joint(f"{spot}/{SERVOS[1]}")
    # The ground's slope and its slabs' seams did not stop it: it is where the route ends.
    assert math.dist((x_servo.qpos[0], y_servo.qpos[0]), end) < 0.5


@pytest.mark.parametrize("shapes", [0, 1000, "models"])
def test_the_m20_fits_the_walks_robot_spawn_point(shapes: int | str) -> None:
    from dimos.packages.m20.utils.usd import m20_sim_usd
    from dimos.packages.sim2.protocols.environments import DIMPI5_LOOP, DIMPI5_LOOP_MODELS
    from dimos.packages.sim2.protocols.sim import compose_usds
    from dimos.utils.usd_utils.assets import resolve_usd_assets
    from dimos.utils.usd_utils.layers import usd_under_namespace

    environment = DIMPI5_LOOP_MODELS if shapes == "models" else DIMPI5_LOOP[shapes]
    spot = environment.mounts.robot.frame
    scene, m20 = environment.usd(), m20_sim_usd()
    # refuses a body that does not fit the spawn point's volume
    compose_usds(
        [
            (resolve_usd_assets(scene.usd, str(environment.path.parent)), None),
            (usd_under_namespace(resolve_usd_assets(m20.usd, str(m20.asset_root)), spot), spot),
        ]
    )
