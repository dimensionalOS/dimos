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

"""Exercise the kitchen through the deployed twist and action entry points with a stepped clock."""

from collections import deque
from collections.abc import Callable
from concurrent.futures import wait
from contextlib import ExitStack
from dataclasses import dataclass, field
from itertools import pairwise
import json
from pathlib import Path
import time
from typing import Literal
from unittest.mock import patch

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest
from dimos.control._control_test_helpers import LocalTransport
from dimos.control.policy_record import PolicyCommandRecord
from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.g1_tracker import read_state
from dimos.evals.agents.lib.g1_coordinator import BodyFeedback, SteppedG1, body_command
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment
from dimos.evals.environments.g1_kitchen import (
    HZ,
    POLICY,
    RELEASE,
    SETTLE,
    SOLVES,
    ControlPosition,
    KitchenEnvironment,
    KitchenRun,
    KitchenSample,
    kitchen_metrics,
)
from dimos.evals.environments.lib.g1_plant import DEX1_PADS
from dimos.evals.environments.lib.gait import GaitObserver, GaitSample
from dimos.evals.types import RunningEnvironment, Trajectory
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.orchestration.action_routine import Routine
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.kitchen_workspace import Measurement
from dimos.robot.unitree.g1.manipulation import ObjectObservation
from dimos.robot.unitree.g1.tin_program import DIAMETER, HEIGHT, TINS
from dimos.robot.unitree.g1.tote_actions import SMALL_TOTE, SURVEYED_TOTE
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.robot.unitree.g1.workspace import (
    WorkspaceEstimate,
    WorkspaceReading,
    WorkspaceVision,
    simulated_calibration,
)
from dimos.sim2.projection import DeviceState, wall_stamp
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.spec.actions import Action, ActionProvider, ActionResult

_CLEAR_TABLE = Routine(
    name="Clear table",
    version=2,
    for_each="tins_on_table",
    steps=(
        Action(verb="approach", target="item"),
        Action(verb="pick", target="item"),
        Action(verb="navigate", target="counter"),
        Action(verb="place", target="counter"),
    ),
)


_DELIVER_TOTE = Routine(
    name="Deliver tote",
    steps=(
        Action(verb="pick", target="tote_sand"),
        Action(verb="carry", target="counter"),
        Action(verb="place", target="counter"),
    ),
)


@dataclass
class _Dispatch:
    """Bind the same reviewed targets once, then require each receipt before advancing."""

    routine: Routine = _CLEAR_TABLE
    observed_delivery: bool = False
    revisit: Action | None = None
    pending: deque[Action] = field(default_factory=deque)
    current: ActionResult | None = None
    next_tick: int = SETTLE
    pickup_blocked: str | None = None
    pickup_revision: str | None = None

    def send(self, provider: ActionProvider) -> None:
        context = provider.action_context()
        if self.current is None and not self.pending:
            if self.observed_delivery:
                # Bind to measured identity, never to the USD body or grader.
                eligible = [o for o in context.objects if "destination" in o.destinations]
                if len(eligible) != 1:
                    raise ValueError(
                        "Delivery needs exactly one tracked load with a reviewed landing"
                    )
                item = eligible[0]
                goal = item.destinations["destination"]
                selection = self.routine.bind([item.target, goal, goal])
                if self.revisit:
                    self.revisit = selection.steps[0]
            else:
                selection = self.routine.expand(context)
            selection.compile(context)
            self.pending.extend(selection.steps)
        elif not self.pending and self.revisit:
            # Resolve the current approach from the new observation. The
            # old table approach is no longer a valid way to this object.
            pick = self.revisit
            offer = next(
                (o for o in context.offers if o.verb == pick.verb and o.target == pick.target), None
            )
            if not offer or not offer.via:
                raise ValueError(f"No measured approach to {pick.target} after delivery")
            self.pending.extend((offer.via, pick))
            self.revisit = None
        # A newly reacquired track can need a few frames at rest. Wait for
        # the bound offer before issuing the first command, never retry it.
        self.pickup_blocked = None
        if self.observed_delivery and self.current is None and self.revisit is None:
            if self.pickup_revision is not None and context.revision != self.pickup_revision:
                raise ValueError("Selection expired while waiting for the initial pickup")
            action = self.pending[0]
            offer = next(
                (o for o in context.offers if (o.verb, o.target) == (action.verb, action.target)),
                None,
            )
            if offer and offer.reason and self.next_tick < SETTLE + HZ:
                self.pickup_blocked = offer.reason
                self.pickup_revision = context.revision
                self.next_tick += 1
                return
        action = self.pending.popleft()
        context.resolve(action, context.revision)
        self.current = provider.start_action(action, context.revision)
        if self.current.action != action:
            raise ValueError(f"Unexpected receipt for {action}")

    def check(self, tick: int, result: ActionResult | None) -> bool:
        if self.current is None or tick < self.next_tick:
            return False
        if result is None or result.id != self.current.id or result.action != self.current.action:
            raise ValueError(f"Lost action receipt for {self.current.action}")
        if result.state == "running":
            return False
        if result.state != "succeeded":
            raise ValueError(
                f"{result.action.verb} {result.action.target} {result.state} • {result.detail}"
            )
        self.current = result
        self.next_tick = tick + HZ // 10
        return not self.pending and self.revisit is None


def _grade_objects(
    frame: KitchenFrame | None, stamp: float, tote: str
) -> dict[str, ObjectObservation]:
    """Sample the plant independently of the provider's belief and selected object."""
    if frame is None or abs(stamp - frame.ts) >= 1 / HZ:
        return {}
    result: dict[str, ObjectObservation] = {}
    for obj in frame.objects:
        name = obj.snapshot.entity
        if name in TINS:
            result[name] = Measurement.cylinder(
                obj, frame.ts, name, diameter=DIAMETER, height=HEIGHT
            ).observation
        elif name == "tote_sand":
            result[tote] = Measurement.read(obj, frame.ts).observation
    return result


class KitchenSubjectConfig(SubjectConfig):
    locomotion: Literal["procedural", "sonic"] = "procedural"
    tote_action_bundle: Path | None = None


class KitchenSubject(EvalSubject):
    config: KitchenSubjectConfig
    _bundle_sha256: str | None = None

    def preflight(self, environment: Environment) -> None:
        if not isinstance(environment, KitchenEnvironment) or self.config.modules:
            raise ValueError("KitchenSubject requires isolated KitchenEnvironment")
        if bundle := self.config.tote_action_bundle:
            if bundle.suffix != ".zip" or not bundle.is_file():
                raise ValueError("Select an existing tote action bundle (.zip)")
            selected = digest(bundle)
            if self._bundle_sha256 is not None and selected != self._bundle_sha256:
                raise ValueError("The selected action bundle changed between cases")
            self._bundle_sha256 = selected
        environment.locomotion = self.config.locomotion

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        if not isinstance(env, KitchenRun):
            raise TypeError("KitchenSubject requires KitchenRun")
        clock = time.monotonic
        deadline = clock() + timeout_s
        samples: list[KitchenSample] = []
        readings: list[WorkspaceReading] = []
        with ExitStack() as stack:
            failure = self._trial(env, stack, samples, readings, lambda: clock() >= deadline)
        # Metrics are re-derived independently from the recording when grading.
        metrics = kitchen_metrics(env.settings, samples, readings)
        metrics["failure"] = failure
        env.artifacts["metrics"].write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")
        result = TrajectoryBuilder(inputs, name="KitchenSubject")
        result.step(
            message=json.dumps(metrics),
            request=env.artifacts["manifest"],
            response=env.artifacts["metrics"],
        )
        return result.build("timeout" if failure == "evaluation wall-clock deadline" else "answer")

    def _trial(
        self,
        env: KitchenRun,
        stack: ExitStack,
        samples: list[KitchenSample],
        readings: list[WorkspaceReading],
        expired: Callable[[], bool],
    ) -> str | None:
        settings, plant = env.settings, env.plant
        backend = plant.backend
        model, data = backend.model, backend.data
        root, torso = plant.body_ids[:2]
        options = dict(plant.control.kwargs)
        bundle = self.config.tote_action_bundle
        if bundle:
            # Use the same selection and compatibility checks as the operator.
            options["tote_action_bundle"] = bundle
        controller = plant.control.module(**options)
        if not isinstance(controller, G1Dex1MotorCoordinator):
            raise TypeError("Expected the paired G1 coordinator")
        io = SteppedG1(stack, backend, controller)
        stack.enter_context(patch("time.time", io.seconds))
        backend.wall_origin_ns = round(io.stamp * 1e9)
        scene = plant.scene
        for port in ("object_contacts", "observations"):
            scene.set_transport(port, LocalTransport())
        grading: deque[KitchenFrame] = deque(maxlen=1)
        stack.callback(scene.object_contacts.subscribe(grading.append))
        if settings.optics is None:
            stack.callback(
                scene.object_contacts.subscribe(controller.object_contacts.transport.publish)
            )
        world = DeviceState()
        world.subscribe(scene.observations, backend.snapshot)
        scene.observe_contacts(world)
        task = controller.get_task(POLICY)
        if not isinstance(task, G1HolosomaTask) or task.kitchen is None:
            raise TypeError("Expected the kitchen-enabled global tracker")
        tins, totes = task.kitchen.tins, task.kitchen.totes
        manifest_path = env.artifacts["manifest"]
        manifest = json.loads(manifest_path.read_text())
        manifest["candidate_sha256"] = totes.digest
        manifest["candidate"] = totes.candidate.model_dump(mode="json")
        expected = (
            self._bundle_sha256
            if bundle
            else digest(SURVEYED_TOTE if settings.optics else SMALL_TOTE)
        )
        if totes.digest != expected:
            raise ValueError("The controller did not load the selected transfer candidate")
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        repick = settings.scenario in ("repick", "delivery")
        camera = env.camera
        if (settings.optics is not None) != (camera is not None):
            raise ValueError("The surveyed experiment requires its physical RGB-D sensor")
        if camera is not None:
            survey = settings.survey
            if survey is None or task.config.root_source != "workspace":
                raise ValueError("Measured delivery needs the surveyed sensor composition")
            calibration = settings.calibration or simulated_calibration(survey)
            feedback = BodyFeedback(stack, plant.body, backend)
            vision = WorkspaceVision(
                calibration,
                survey,
                task.config.pelvis_frame,
                camera.info,
                world_frame=task.config.root_frame,
            )
            estimates = env.store.stream("workspace", WorkspaceReading, codec="pickle")
        data.qpos[plant.joint_q] = task.default_q
        data.qvel[:] = 0
        if error := settings.setup_error:
            # Move the physical object only. The controller must reobserve it.
            body_id = model.body("/apartment/tote_sand").id
            joint = int(model.body_jntadr[body_id])
            if joint < 0 or model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_FREE:
                raise ValueError("Expected the load to have a free joint")
            address = int(model.jnt_qposadr[joint])
            data.qpos[address : address + 2] += error.load_xy_m
            quat = data.qpos[address + 3 : address + 7]
            quat[:] = (
                Rotation.from_euler("z", error.load_yaw_rad)
                * Rotation.from_quat(quat, scalar_first=True)
            ).as_quat(scalar_first=True)
        mujoco.mj_forward(model, data)

        # Use the observer's left/right order for every per-foot signal.
        # Holosoma's keypoints list the right ankle first.
        ankles = ("main/left_ankle_roll_link", "main/right_ankle_roll_link")
        left_ankle, right_ankle = (model.body(name).id for name in ankles)
        observer = GaitObserver(model, ankles, floor_z=0)
        trace = env.store.stream("kitchen", KitchenSample, codec="pickle")
        poses = env.store.stream("poses", dict, codec="pickle")
        feet: list[GaitSample] = []
        loaded = False
        fixture_load = 0.0

        # The G1 ankle links point along the sole. Each row-major
        # rotation's [2, 0] is the vertical component of that axis.
        def pitch_deg(body: int) -> float:
            return float(np.degrees(np.arcsin(np.clip(-data.xmat[body, 6], -1, 1))))

        # Solver contacts with the static worktops include the torso,
        # hips and hands. Exclude sole contacts on the floor and the load.
        robot = np.array([model.body(i).name.startswith("main/") for i in range(model.nbody)])
        load_body = model.body("/apartment/tote_sand").id if repick else -1
        fingers = {model.body(name).id: i for i, name in enumerate(DEX1_PADS)} if repick else {}
        pinches: list[float] = []
        carrying = False
        wrench = np.zeros(6)
        if settings.record_actuators:
            commands = env.store.stream("motor_command", MotorCommandArray, codec="lcm")
            records = env.store.stream("policy_command_record", PolicyCommandRecord, codec="pickle")
            states = env.store.stream("joint_state", JointState, codec="lcm")
            stack.callback(
                controller.g1_motor_command.subscribe(
                    lambda command: commands.append(command, ts=command.timestamp)
                )
            )
            stack.callback(
                controller.policy_command_record.subscribe(
                    lambda record: records.append(record, ts=record.ts)
                )
            )
            measured_q, measured_dq = data.qpos[plant.joint_q], data.qvel[plant.joint_v]

        def observe(start: float, state: mujoco.MjData) -> None:
            nonlocal fixture_load, measured_q, measured_dq
            if settings.record_actuators:
                # The actuator force of this solve belongs to the encoders at
                # its start, before MuJoCo advanced q/dq. Timestamp inside
                # that sample's interval to avoid rounding a step backwards.
                ts = origin + start + 0.5 * model.opt.timestep
                reading_at_solve = JointState(
                    ts=ts,
                    name=G1_JOINT_NAMES,
                    position=measured_q.tolist(),
                    velocity=measured_dq.tolist(),
                    effort=state.qfrc_actuator[plant.joint_v].tolist(),
                )
                if settings.feedback_noise:
                    reading_at_solve = settings.feedback_noise.instrument(
                        reading_at_solve, round(start / model.opt.timestep)
                    )
                states.append(reading_at_solve, ts=ts)
                measured_q, measured_dq = state.qpos[plant.joint_q], state.qvel[plant.joint_v]
            feet.append(observer.sample(state, loaded=loaded, solve_start=start))
            if repick:
                pad_n = [0.0] * len(fingers)
                for index in np.flatnonzero(state.contact.pos[:, 2] > 0.3):
                    a, b = model.geom_bodyid[state.contact.geom[index]]
                    if (a == 0 and robot[b]) or (b == 0 and robot[a]):
                        mujoco.mj_contactForce(model, state, int(index), wrench)
                        fixture_load = max(fixture_load, float(wrench[0]))
                    elif carrying and load_body in (a, b):
                        finger = fingers.get(b if a == load_body else a)
                        if finger is not None:
                            mujoco.mj_contactForce(model, state, int(index), wrench)
                            pad_n[finger] += float(wrench[0])
                if carrying:
                    pinches.append(min(pad_n))

        dispatch = _Dispatch() if settings.scenario == "clear_table" else None
        if repick:
            dispatch = _Dispatch(
                _DELIVER_TOTE,
                observed_delivery=camera is not None,
                revisit=_DELIVER_TOTE.steps[0] if settings.scenario == "repick" else None,
            )
        release = None if dispatch else SETTLE + settings.ticks
        pending_roots: deque[tuple[int, Odometry]] = deque()
        pending_loads: deque[tuple[int, WorkspaceEstimate]] = deque()
        origin = io.stamp
        for tick in range(SETTLE + settings.ticks + RELEASE):
            if expired():
                return "evaluation wall-clock deadline"
            if release is not None and tick >= release + RELEASE:
                return None
            frame = backend.frame()
            # Use one acquisition timestamp for every device. Computing
            # seconds as origin + tick/HZ can round the IMU one ULP behind
            # its camera even when both were sampled on the same step.
            stamp = wall_stamp(frame)
            if stamp is None or abs(stamp - (origin + tick / HZ)) > 1e-6:
                raise ValueError("Missing or inconsistent sensor acquisition clock")
            state = read_state(model, data, plant.joint_q, plant.joint_v, root)
            rot = Rotation.from_quat(state.quat, scalar_first=True)
            io.stamp = stamp
            grading.clear()
            scene.observations.transport.publish(frame)
            fallen = False
            reading = None
            if camera is None:
                odometry = plant.body.odometry(
                    np.r_[state.position, state.quat[[1, 2, 3, 0]]],
                    np.r_[state.velocity, rot.apply(state.gyro)],
                    stamp,
                )
                io.feedback(state, odometry)
                fallen = odometry.position.z < 0.65
                io.hands(frame)
            else:
                joints, imu = feedback.read(frame, stamp)
                if settings.feedback_noise:
                    joints, imu = settings.feedback_noise.apply(joints, imu, tick)
                motors = io.hands(frame, measured=True)
                if (arrival := settings.frame_arrival(tick)) is not None:
                    color, depth = camera.capture(data, stamp)
                    reading = vision.observe(
                        color, depth, imu, joints, motors["left"], motors["right"]
                    )
                    estimates.append(reading, ts=stamp)
                    if reading.odometry is not None and arrival.pelvis is not None:
                        pending_roots.append((tick + arrival.pelvis, reading.odometry))
                    if reading.load is not None and arrival.load is not None:
                        pending_loads.append((tick + arrival.load, reading.load))
                io.publish_sensors(joints, imu, None)
                # Several frames can arrive between two body updates. Drain
                # each topic in order, without restamping a stale reading.
                while pending_roots and pending_roots[0][0] <= tick:
                    odometry = pending_roots.popleft()[1]
                    controller.g1_odom.transport.publish(odometry)
                    fallen |= odometry.position.z < 0.65
                while pending_loads and pending_loads[0][0] <= tick:
                    controller.workspace_estimate.transport.publish(pending_loads.popleft()[1])
            if tick < HZ:
                controller.left_gripper_command.transport.publish(Float32(data=1.0))
                controller.right_gripper_command.transport.publish(Float32(data=1.0))
            if dispatch is not None:
                if tick == dispatch.next_tick and release is None:
                    try:
                        dispatch.send(controller)
                    except ValueError as exc:
                        return str(exc)
            elif tick >= SETTLE:
                stick = settings.stick_sample(tick - SETTLE)
                if stick is not None:
                    x, y, yaw = stick
                    controller.twist_command.transport.publish(
                        Twist(linear=[x, y, 0.0], angular=[0.0, 0.0, yaw])
                    )
            command = io.tick()
            if task.fault_reason or command is None:
                return task.fault_reason or "no body command"
            # Virtual time has no relationship to inference wall time. Make
            # each prediction available on the following virtual tick, while
            # keeping the production 50 Hz control path fully asynchronous.
            if task.learned_active and task.learned and (pending := task.learned.future):
                if not wait([pending], timeout=1.0).done:
                    return "reference planner inference timeout"
            receipt = totes.current if repick else tins.current
            if (
                dispatch
                and dispatch.current
                and (receipt is None or receipt.id != dispatch.current.id)
            ):
                receipt = controller.action_context().current
            issue = None
            if dispatch and release is None:
                try:
                    if dispatch.check(tick, receipt):
                        release = tick + 1
                except ValueError as exc:
                    issue = str(exc)
            objects = _grade_objects(grading[0] if grading else None, stamp, settings.tote_id)
            loaded = any(
                max(o.finger_forces) >= 3 and o.measured_support < 0.5 for o in objects.values()
            )
            pelvis = tuple(state.position.tolist())
            # Grade what was available after the policy tick, even on ticks
            # without a new camera frame. These values never feed the task.
            root_input = load_input = None
            if camera is not None:
                if task.current_root is not None and task.localization.odom is not None:
                    root_input = ControlPosition(
                        task.localization.odom.ts, tuple(task.current_root.position.tolist())
                    )
                if totes.latest is not None:
                    load_input = ControlPosition(
                        totes.last_capture, totes.latest.observation.object_position
                    )
            chest = tuple(data.xpos[torso].tolist())
            foot_pitch = pitch_deg(left_ankle), pitch_deg(right_ankle)
            poses.append(
                {
                    "frame": tick,
                    "sim_time": float(data.time),
                    "qpos": data.qpos.copy(),
                    "qvel": data.qvel.copy(),
                    "pose": pelvis,
                    "reference_mode": task.mode,
                    "drive_input": task.command.copy(),
                    "status": (
                        f"{receipt.action.verb} {receipt.action.target} / {receipt.phase} / {receipt.state}"
                        if receipt
                        else settings.scenario
                    ),
                },
                ts=stamp,
            )
            fixture_load = 0.0
            feet.clear()
            pinches.clear()
            carrying = bool(receipt and receipt.action.verb == "carry")
            # Body delay can be identified from signed motor receipts. A
            # separately clocked gripper has its own transport delay.
            substeps = settings.solves_per_tick // SOLVES
            events = sorted({settings.delay_steps, settings.hand_delay, SOLVES})
            if events[0]:
                backend.advance(events[0] * substeps, on_substep=observe)
            for start, end in pairwise(events):
                if start == settings.hand_delay:
                    io.write_hands(
                        required=any(task.can_command_gripper(g.name) for g in task.grippers)
                    )
                targets = [body_command(command)] if start == settings.delay_steps else []
                backend.advance((end - start) * substeps, targets, on_substep=observe)
            sample = KitchenSample(
                stamp,
                pelvis,
                float(rot.as_euler("xyz")[2]),
                chest,
                tuple(feet),
                objects,
                receipt,
                totes.possession if repick else tins.possession,
                foot_pitch,
                fixture_load,
                tuple(pinches),
                control_pelvis=root_input,
                control_load=load_input,
                pickup_blocked=dispatch.pickup_blocked if dispatch else None,
            )
            trace.append(sample, ts=stamp)
            samples.append(sample)
            if reading is not None:
                readings.append(reading)
            if issue:
                return issue
            # Even the early abort must use the localization delivered to
            # the controller. An occlusion expires through its normal watchdog.
            if fallen:
                return "pelvis below 65 cm"
        return (
            None
            if release is not None and release <= SETTLE + settings.ticks
            else "routine exceeded simulated time"
        )
