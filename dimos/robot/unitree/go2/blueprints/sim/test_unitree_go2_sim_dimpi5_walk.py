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
# The Go2 USD and the walk's map are data archives, over the hosted runner's pull cap.
pytestmark = pytest.mark.self_hosted


def test_the_go2_and_four_walkers_sit_on_the_walks_spawn_points_with_nav_driving_the_go2() -> None:
    from dimos.robot.unitree.go2.blueprints.sim.unitree_go2_sim_dimpi5_walk import (
        unitree_go2_sim_dimpi5_walk,
    )

    solid = unitree_go2_sim_dimpi5_walk.solidify()
    atoms = [
        replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
        for atom in solid.active_blueprints
    ]
    HardwareModule.blueprint_checks(atoms)
    TfModule.blueprint_checks(atoms)
    names = {atom.name for atom in atoms}
    assert {"robot/go2webrtcsim", "robot/l1/siml1"} <= names
    assert {f"walker_{n}/pedestriansim" for n in range(4)} <= names
    # What the nav stack sends reaches the Go2 from outside its namespace.
    go2 = next(atom for atom in atoms if atom.name == "robot/go2webrtcsim")
    shared = {s.name for s in go2.streams if (go2.name, s.name) not in solid.remapping_map}
    assert {"cmd_vel", "odom"} <= shared


def test_the_walks_map_loads_with_its_spawn_points_and_a_walker_walks_its_route_over_it() -> None:
    """The map as MuJoCo builds it: its five spawn points, and a walker on the uneven ground of the street getting to the end of its route at a walking pace."""
    import math

    import mujoco

    from dimos.packages.sim2.modules.pedestrian.module import SERVOS, PedestrianSimConfig
    from dimos.packages.sim2.protocols.drives import usd_drives
    from dimos.packages.sim2.protocols.environments import DIMPI5_WALK
    from dimos.packages.sim2.protocols.scene import scene_spawn_points
    from dimos.packages.sim2.protocols.sim import JointCommand, SimulatedRobot, compose_usds
    from dimos.packages.sim2_mujoco.modules.mujoco.backend import MujocoBackend
    from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSimConfig
    from dimos.robot.unitree.go2.blueprints.sim.unitree_go2_sim_dimpi5_walk import WALKERS
    from dimos.utils.usd_utils.assets import resolve_usd_assets
    from dimos.utils.usd_utils.layers import usd_under_namespace

    scene = DIMPI5_WALK.usd()
    assert len(scene_spawn_points(scene.usd, scene.asset_root)) == 5
    mount, speed, route = WALKERS[0]
    spot = mount.frame
    walker = PedestrianSimConfig().usd
    world = compose_usds(
        [
            (resolve_usd_assets(scene.usd, str(DIMPI5_WALK.path.parent)), None),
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
    # The ground's 0.2 m steps did not stop it: it is where the route ends.
    assert math.dist((x_servo.qpos[0], y_servo.qpos[0]), end) < 0.5


def test_the_go2_drives_down_the_walk_unhindered_by_its_uneven_ground() -> None:
    """The kinematic Go2 (fixed height, sliding on its servos) driven from its spawn point along the walk: the ground, which sensors see and nothing touches, never stops it."""
    import math

    import mujoco

    from dimos.packages.sim2.protocols.drives import usd_drives
    from dimos.packages.sim2.protocols.environments import DIMPI5_WALK
    from dimos.packages.sim2.protocols.sim import JointCommand, SimulatedRobot, compose_usds
    from dimos.packages.sim2_mujoco.modules.mujoco.backend import MujocoBackend
    from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSimConfig
    from dimos.robot.unitree.go2.blueprints.sim.unitree_go2_sim_dimpi5_walk import WALKERS
    from dimos.robot.unitree.go2.webrtc_sim import SERVOS, Go2WebRtcSimConfig
    from dimos.utils.usd_utils.assets import resolve_usd_assets
    from dimos.utils.usd_utils.frames import usd_frame_pose
    from dimos.utils.usd_utils.layers import usd_under_namespace

    spot = DIMPI5_WALK.mounts.robot.frame
    go2 = Go2WebRtcSimConfig().usd
    scene = DIMPI5_WALK.usd()
    world = compose_usds(
        [
            (resolve_usd_assets(scene.usd, str(DIMPI5_WALK.path.parent)), None),
            (usd_under_namespace(resolve_usd_assets(go2.usd, str(go2.asset_root)), spot), spot),
        ]
    )
    pacing = {
        name: MujocoSimConfig.model_fields[name].default
        for name in ("speed", "max_burst_seconds", "resend_tolerance")
    }
    backend = MujocoBackend(world, [SimulatedRobot(spot, go2, free=False)], **pacing)
    model, data = backend.model, backend.data
    gains = tuple(usd_drives(go2.usd, go2.asset_root)[name][1] for name in SERVOS)
    servo = {name: data.joint(f"{spot}/{name}") for name in SERVOS}
    # Down the walk to where walker_0 starts, about 5 m on, in the robot spawn point's frame (the walkers touch nothing either, so none is in its way).
    mount, _, _ = WALKERS[0]
    start, there = (
        usd_frame_pose(scene.usd, frame, scene.asset_root)[:2, 3] for frame in (spot, mount.frame)
    )
    target = tuple(there - start)
    # About the Go2 nav stack's cruising speed.
    pace = 0.5
    for _ in range(round(2 * math.hypot(*target) / pace / model.opt.timestep)):
        x, y = servo["x"].qpos[0], servo["y"].qpos[0]
        if math.dist((x, y), target) < 0.2:
            break
        heading = math.atan2(target[1] - y, target[0] - x)
        velocity = (pace * math.cos(heading), pace * math.sin(heading), 0.0)
        backend.apply([JointCommand(spot, SERVOS, velocity=velocity, kp=(0.0,) * 3, kd=gains)])
        backend._apply_pending()
        mujoco.mj_step(model, data)
    assert math.dist((servo["x"].qpos[0], servo["y"].qpos[0]), target) < 0.2
