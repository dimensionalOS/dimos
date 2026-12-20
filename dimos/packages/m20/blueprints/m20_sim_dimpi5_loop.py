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

"""A simulated M20 on the loop dimpi5 walked around a block (1.4 km, its Point-LIO map loop-closed by GSC and the Map Editor, fit as primitives at four fidelities), among four pedestrians walking stretches of that same walk: send it a goal from Controller."""

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.packages.m20.blueprints.m20 import m20_sim
from dimos.packages.m20.utils.constants import constants
from dimos.packages.sim2.modules.camera.chase import ChaseCamera
from dimos.packages.sim2.modules.camera.module import SimCamera
from dimos.packages.sim2.modules.pedestrian.module import PedestrianSim
from dimos.packages.sim2.modules.traffic.module import TrafficSim
from dimos.packages.sim2.protocols.environments import DIMPI5_LOOP, DIMPI5_LOOP_MODELS
from dimos.packages.sim2.protocols.scene import Environment
from dimos.simulation.sensors.airy.lidar import RETURNS as AIRY_RETURNS
from dimos.utils.data import LfsPath

# Every level shares the walk's spawn points.
MOUNTS = DIMPI5_LOOP[0].mounts

# Each walker: its spawn point, its pace (people on a street walk at different ones), and its route, where the recorder walked from that spawn point on, as (x, y) in metres (fit_environment.py writes them).
WALKERS = [
    (
        MOUNTS.walker_0,
        1.3,
        [
            (0.0, 0.0),
            (1.33, -0.73),
            (2.65, -1.54),
            (3.93, -2.33),
            (5.29, -3.08),
            (6.49, -3.75),
            (7.85, -4.5),
        ],
    ),
    (
        MOUNTS.walker_1,
        1.1,
        [
            (0.0, 0.0),
            (0.77, 1.31),
            (1.47, 2.71),
            (1.93, 4.16),
            (2.27, 5.54),
            (2.64, 6.97),
            (3.14, 8.4),
        ],
    ),
    (
        MOUNTS.walker_2,
        1.4,
        [
            (0.0, 0.0),
            (-0.22, -1.54),
            (-0.19, -2.97),
            (0.04, -4.51),
            (0.18, -5.95),
            (0.25, -7.49),
            (0.11, -9.05),
        ],
    ),
    (
        MOUNTS.walker_3,
        1.2,
        [
            (0.0, 0.0),
            (-1.33, 0.75),
            (-2.69, 1.46),
            (-3.95, 2.21),
            (-5.39, 2.87),
            (-6.72, 3.45),
            (-7.99, 4.11),
        ],
    ),
]


_WALKING = [
    PedestrianSim.attach(mount, route=route, speed=speed) for mount, speed, route in WALKERS
]

# The loop at each fidelity: only its ground, then its 10, 100 and 1000 biggest things on it.
m20_sim_dimpi5_loop_0 = autoconnect(m20_sim(DIMPI5_LOOP[0], MOUNTS.robot), *_WALKING)
m20_sim_dimpi5_loop_10 = autoconnect(m20_sim(DIMPI5_LOOP[10], MOUNTS.robot), *_WALKING)
m20_sim_dimpi5_loop_100 = autoconnect(m20_sim(DIMPI5_LOOP[100], MOUNTS.robot), *_WALKING)
m20_sim_dimpi5_loop_1000 = autoconnect(m20_sim(DIMPI5_LOOP[1000], MOUNTS.robot), *_WALKING)
# The loop as models made from the recording (its corrected map's odom frame): its own walkers, on routes along that walk (assemble_scene.py writes them).
MODELS_MOUNTS = DIMPI5_LOOP_MODELS.mounts
MODELS_WALKERS = [
    (
        MODELS_MOUNTS.walker_0,
        1.3,
        [
            (0.0, 0.0),
            (1.28, -0.91),
            (2.47, -1.8),
            (3.69, -2.62),
            (4.93, -3.41),
            (6.25, -4.28),
            (7.47, -5.04),
        ],
    ),
    (
        MODELS_MOUNTS.walker_1,
        1.1,
        [
            (0.0, 0.0),
            (0.67, 1.43),
            (1.25, 2.8),
            (1.79, 4.21),
            (2.4, 5.55),
            (3.1, 6.87),
            (3.78, 8.18),
        ],
    ),
    (
        MODELS_MOUNTS.walker_2,
        1.4,
        [(0.0, 0.0), (-0.63, -1.43), (-1.08, -2.89), (-1.29, -4.34), (-1.29, -5.86), (-1.29, -7.3)],
    ),
    (
        MODELS_MOUNTS.walker_3,
        1.2,
        [(0.0, 0.0), (-1.26, 0.88), (-2.58, 1.68), (-3.76, 2.48), (-5.09, 3.25), (-6.45, 3.96)],
    ),
]
m20_sim_dimpi5_loop_models = autoconnect(
    m20_sim(DIMPI5_LOOP_MODELS, MODELS_MOUNTS.robot),
    *(
        PedestrianSim.attach(mount, route=route, speed=speed)
        for mount, speed, route in MODELS_WALKERS
    ),
)

# The live loop scene (recording2sim's sim_live, every agent's work composed from its layers) with its traffic layer (lanes, the walk as a walkway, parking spots from the parked cars, crosswalks where the walk crossed a road): 40 people and 12 cars placed within 30 m of the robot's spawn, moved by the traffic runtime (TrafficSim on the scene's `traffic` spawn point, its origin), and a camera across the street watching them (the traffic layer's traffic_watch spawn point).
DIMPI5_LOOP_TRAFFIC = Environment(
    LfsPath("dimpi5_loop_live_local/scene.usda"),
    "dimpi5_loop/spawns/robot",
    "dimpi5_loop/spawns/traffic",
    "dimpi5_loop/spawns/traffic_watch",
    # a still spot on the walk for the chase camera to sit on (no robot's, so it hides nothing it draws)
    "dimpi5_loop/spawns/walker_0",
)
m20_sim_dimpi5_loop_traffic = autoconnect(
    m20_sim(DIMPI5_LOOP_TRAFFIC, DIMPI5_LOOP_TRAFFIC.mounts.robot),
    TrafficSim.attach(
        DIMPI5_LOOP_TRAFFIC.mounts.traffic,
        scene=str(DIMPI5_LOOP_TRAFFIC.path),
        # a busy street around the robot: 40 people and 12 cars placed within 30 m of the walk beside its spawn
        people=40,
        cars=12,
        center=(-2.0, -8.0),
        near=30.0,
        rate_hz=10.0,  # a runtime step of ~67 ms for 52 agents
        # no car vanishes or appears within the M20's lidars' range
        unseen_beyond=AIRY_RETURNS.max_range,
    ),
    SimCamera.attach(
        DIMPI5_LOOP_TRAFFIC.mounts.traffic_watch, width=960, height=540, fovy=50.0, rate_hz=15.0
    ),
    # --choice ChaseCamera=on: a third-person camera following the robot, swinging round trees to keep it in sight (on a still spawn point it never draws from)
    ChoiceAtom(
        name="ChaseCamera",
        default="off",
        choices={
            "on": ChaseCamera.attach(
                DIMPI5_LOOP_TRAFFIC.mounts.walker_0,
                target=f"{DIMPI5_LOOP_TRAFFIC.mounts.robot.name}/{constants.base_frame}",
            ),
            "off": autoconnect(),
        },
    ),
)
