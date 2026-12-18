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
import threading
import uuid

import mujoco
import pytest

# The arm and its table are USD layers, which MuJoCo reads only with mujoco-usd.
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect, config_defaults
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.tf_module import TfModule
from dimos.core.transport_factory import make_transport
from dimos.hardware.hardware_module import HardwareModule
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.packages.openyam_sim.dual import DualOpenYamArmSim, DualOpenYamArmSimConfig
from dimos.packages.openyam_sim.environment import ARM_TABLE, DUAL_ARM_TABLE
from dimos.packages.openyam_sim.module import OPENYAM_SIM_JOINTS, OPENYAM_USD, OpenYamSim
from dimos.packages.sim2.protocols.sim import on_mount
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim
from dimos.robot.manipulators.openyam.config import OPENYAM, OPENYAM_HOME_JOINTS

# Joint 1 turns about the vertical, so gravity pulls it nowhere and it settles on its target (rad); the jaw is a stiff servo on a light finger (m).
SETTLED_JOINT1, SETTLED_JAW = 0.02, 0.002
# The dual arm's jaw reports an opening, 0 shut to 1 open: the single jaw's tolerance as a share of its travel.
SETTLED_OPENING = SETTLED_JAW / abs(
    OPENYAM.gripper_travel()["joint7"][1] - OPENYAM.gripper_travel()["joint7"][0]
)
# Long enough for a cold world build (USD read and MuJoCo compile) on a loaded machine; a bound on failure, not a timing check.
WORLD_START_BOUND = 300.0


def test_the_openyam_usd_compiles_with_a_servo_per_driven_joint_and_its_jaw_mimic() -> None:
    model = mujoco.MjSpec.from_file(str(OPENYAM_USD)).compile()
    driven = {
        model.joint(model.actuator_trnid[a, 0]).name.rpartition("/")[2] for a in range(model.nu)
    }
    assert driven == {name.rpartition("/")[2] for name in OPENYAM_SIM_JOINTS}
    # The second finger follows the first, as the URDF's mimic has it.
    assert model.neq == 1
    # Its visual meshes collide with nothing.
    visual = [g for g in range(model.ngeom) if model.geom_group[g] == 2]
    assert visual and not any(model.geom_contype[g] or model.geom_conaffinity[g] for g in visual)


def test_the_blueprint_stands_the_arm_on_the_table_on_the_real_arms_streams() -> None:
    from dimos.packages.openyam_sim.blueprints import openyam_sim

    solid = openyam_sim.solidify()
    atoms = [
        replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
        for atom in solid.active_blueprints
    ]
    HardwareModule.blueprint_checks(atoms)
    TfModule.blueprint_checks(atoms)
    topic = {
        (atom.module, stream.name): solid.remapping_map.get((atom.name, stream.name), stream.name)
        for atom in atoms
        for stream in atom.streams
    }
    # coordinator-openyam's wiring: its commands reach the arm, the arm's joint_state reaches it.
    assert topic[(OpenYamSim, "position_command")] == "arm_position_command"
    assert topic[(OpenYamSim, "joint_state")] == "joint_state"
    coordinator = next(atom.module for atom in atoms if atom.name == "ControlCoordinator")
    assert topic[(coordinator, "arm_position_command")] == "arm_position_command"
    assert topic[(coordinator, "arm_joint_state")] == "joint_state"


def test_a_position_command_moves_the_simulated_arm() -> None:
    domain = f"openyam-sim-test-{uuid.uuid4().hex[:8]}"
    blueprint = autoconnect(
        MujocoSim.blueprint(env=ARM_TABLE, cache_world=False),
        on_mount(
            OpenYamSim.blueprint(attached_to=ARM_TABLE.mounts.arm.name),
            ARM_TABLE.mounts.arm,
            shared={"position_command", "joint_state"},
        ),
    ).solidify()
    overrides = {"g": {"viewer": "none", "zenoh_domain": domain}}
    parsed = BlueprintConfigParser(blueprint).parse(environ={}, overrides=overrides)
    # Joint 1 turned 0.6 rad from home and the jaw half open, away from both its limits.
    closed, opened = OPENYAM.gripper_travel()["joint7"]
    target = [OPENYAM_HOME_JOINTS[0] + 0.6, *OPENYAM_HOME_JOINTS[1:], (closed + opened) / 2]
    arrived = threading.Event()
    latest: list[JointState] = []

    def on_reading(reading: JointState) -> None:
        latest[:] = [reading]
        position = dict(zip(reading.name, reading.position, strict=True))
        if all(abs(position[name] - goal) < settled for name, goal, settled in _ends(target)):
            arrived.set()
            return
        # Each reading is answered with the target, so no command is lost to a subscriber not yet up.
        command.broadcast(None, JointState(name=list(OPENYAM_SIM_JOINTS), position=target))

    # Built first: it puts this process on the bus its modules are on, which the transports below then join.
    coordinator = ModuleCoordinator.build(blueprint, parsed)
    command = make_transport("position_command", JointState)
    readings = make_transport("joint_state", JointState)
    unsubscribe = readings.subscribe(on_reading)
    try:
        assert arrived.wait(WORLD_START_BOUND), f"the arm never reached {target}: {latest}"
    finally:
        unsubscribe()
        coordinator.stop()


def _ends(target: list[float]) -> list[tuple[str, float, float]]:
    """The joints a gravity-free settle is checked on, each with how close it must come: joint 1 (about the vertical) and the jaw."""
    return [
        (OPENYAM_SIM_JOINTS[0], target[0], SETTLED_JOINT1),
        (OPENYAM_SIM_JOINTS[-1], target[-1], SETTLED_JAW),
    ]


def test_the_dual_blueprint_stands_two_arms_on_the_real_dual_arms_streams() -> None:
    from dimos.packages.openyam_sim.blueprints import dual_openyam_sim
    from dimos.robot.manipulators.dual_openyam.config import DUAL_OPENYAM

    solid = dual_openyam_sim.solidify()
    atoms = [
        replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
        for atom in solid.active_blueprints
    ]
    HardwareModule.blueprint_checks(atoms)
    TfModule.blueprint_checks(atoms)
    arms = [atom for atom in atoms if atom.module is DualOpenYamArmSim]
    assert sorted(atom.name for atom in arms) == [
        "left/dualopenyamarmsim",
        "right/dualopenyamarmsim",
    ]
    for atom in [*arms, next(atom for atom in atoms if atom.name == "ControlCoordinator")]:
        topics = {solid.remapping_map.get((atom.name, s.name), s.name) for s in atom.streams}
        assert {"arm_position_command", "joint_state"} & topics
    # Between them, the two arms report every joint the real dual connection does, by the same names.
    reported = {
        name
        for side in ("left", "right")
        for name in DualOpenYamArmSimConfig(side=side).joint_names
    }
    assert reported == {f"arm/{name}" for name in DUAL_OPENYAM.joint_names}


def test_a_position_command_moves_both_simulated_dual_arms() -> None:
    domain = f"dual-openyam-sim-test-{uuid.uuid4().hex[:8]}"
    blueprint = autoconnect(
        MujocoSim.blueprint(env=DUAL_ARM_TABLE, cache_world=False),
        *(
            on_mount(
                DualOpenYamArmSim.blueprint(
                    attached_to=getattr(DUAL_ARM_TABLE.mounts, side).name, side=side
                ),
                getattr(DUAL_ARM_TABLE.mounts, side),
                shared={"position_command", "joint_state"},
            )
            for side in ("left", "right")
        ),
    ).solidify()
    overrides = {"g": {"viewer": "none", "zenoh_domain": domain}}
    parsed = BlueprintConfigParser(blueprint).parse(environ={}, overrides=overrides)
    # Each joint 1 turned 0.6 rad away from home, opposite ways, and each jaw half open.
    target = {
        **{
            f"arm/{side}_joint{i}": home
            for side in ("left", "right")
            for i, home in enumerate(OPENYAM_HOME_JOINTS, start=1)
        },
        "arm/left_joint1": 0.6,
        "arm/right_joint1": -0.6,
        "arm/left_gripper": 0.5,
        "arm/right_gripper": 0.5,
    }
    checked = {
        "arm/left_joint1": SETTLED_JOINT1,
        "arm/right_joint1": SETTLED_JOINT1,
        "arm/left_gripper": SETTLED_OPENING,
        "arm/right_gripper": SETTLED_OPENING,
    }
    arrived = threading.Event()
    latest: dict[str, float] = {}

    def on_reading(reading: JointState) -> None:
        # Each arm reports its own side; together they are the pair's joint_state.
        latest.update(zip(reading.name, reading.position, strict=True))
        if all(
            name in latest and abs(latest[name] - target[name]) < settled
            for name, settled in checked.items()
        ):
            arrived.set()
            return
        command.broadcast(None, JointState(name=list(target), position=list(target.values())))

    # Built first: it puts this process on the bus its modules are on, which the transports below then join.
    coordinator = ModuleCoordinator.build(blueprint, parsed)
    command = make_transport("position_command", JointState)
    readings = make_transport("joint_state", JointState)
    unsubscribe = readings.subscribe(on_reading)
    try:
        assert arrived.wait(WORLD_START_BOUND), f"the arms never reached {target}: {latest}"
    finally:
        unsubscribe()
        coordinator.stop()
