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

"""Practice a two-action G1 routine on delivered sensors in the stepped Sim2 evaluator."""

from contextlib import ExitStack
import json
from pathlib import Path
import tempfile
import time
from typing import Any
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.agents.skills.contextual import ContextualSkills
from dimos.autoresearch.artifact import digest
from dimos.control._control_test_helpers import LocalTransport
from dimos.control.policy_record import PolicyCommandRecord
from dimos.control.tasks.g1_anchor_task.packing import AnchorPackingTask
from dimos.control.tasks.g1_anchor_task.profile import (
    MODEL_FILES as ANCHOR_FILES,
    anchor_packing_task,
)
from dimos.control.tasks.g1_sonic_wbc_task.dex1 import SonicDex1Task
from dimos.core.coordination.blueprints import BlueprintAtom
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.lib.g1_coordinator import BodyFeedback, SteppedG1, body_command
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment
from dimos.evals.environments.g1_packing import PackingEnvironment, PackingRun
from dimos.evals.environments.lib.g1_plant import surveyed_assembly
from dimos.evals.types import RunningEnvironment, Trajectory
from dimos.mapping.relocalization.position_icp import PositionICP
from dimos.memory.store.base import Store
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.robot.unitree.g1.body_reference import BodyState
from dimos.robot.unitree.g1.body_sim import G1BodySim
from dimos.robot.unitree.g1.lio import g1_lidar_mount
from dimos.robot.unitree.g1.motion_reference import FloatArray
from dimos.robot.unitree.g1.onboard_workspace import simulated_head_mount
from dimos.robot.unitree.g1.packing import PackingFeedback, PackingProgram, PackingSite
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.packing_artifact import open_packing_candidate, resolve_scene_model
from dimos.robot.unitree.g1.packing_control import PackingControl, PackingReference
from dimos.robot.unitree.g1.survey_tracking import SurveyOdometry, SurveyReading
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.sim2.mujoco.ray_scene import RayScene
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import wall_stamp
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.module import SimCameraModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.simulation.sensors.mid360.lidar import sim_mid360
from dimos.simulation.sensors.mid360.pattern import POINT_RATE
from dimos.spec.actions import Action, ActionContext, ActionProvider

_SETTLE = 100
_MAX_TICKS = 50 * 95


class _Delivery:
    """Bounded simulated sensor transport shared by the plant and sensor-only replay.

    One registration is available when starting the coordinator on its mark.
    Later fixes, registered views and shaft feedback arrive independently.
    Never change acquisition times to conceal delay.
    """

    def __init__(
        self,
        feedback: PackingFeedback,
        lens: CameraIntrinsics,
        mount: Registration,
        pose_delay_ticks: int,
        image_delay_ticks: int,
        jaw_delay_ticks: int,
    ) -> None:
        self.feedback = feedback
        self.lens = lens
        self.mount = mount
        self.pose_delay = pose_delay_ticks
        self.image_delay = max(image_delay_ticks, pose_delay_ticks)
        self.jaw_delay = jaw_delay_ticks
        self.roots: dict[int, Odometry] = {}
        self._clouds: dict[float, FloatArray] = {}
        self.hands: dict[int, tuple[float, JointState, JointState]] = {}
        self.captures: dict[int, tuple[str, SurveyReading, Image, Image]] = {}

    def scan(self, reading: SurveyReading, points: FloatArray, mount: FloatArray) -> None:
        survey = self.feedback.survey
        if survey is not None and survey.pending:
            self._clouds[reading.root.ts] = reading.registered_points(points, mount)

    def odom(self, tick: int, reading: SurveyReading | None) -> Odometry | None:
        if reading:
            self.roots[tick + (self.pose_delay if tick else 0)] = reading.root
        arrived = self.roots.pop(tick, None)
        if arrived and arrived.ts in self._clouds:
            cloud = self._clouds.pop(arrived.ts)
            if self.feedback.survey and self.feedback.survey.pending:
                self.feedback.scan(arrived.ts, cloud)
        return arrived

    def publish(
        self,
        tick: int,
        now: float,
        motors: tuple[JointState, JointState] | None,
        capture: tuple[str, SurveyReading, Image, Image] | None,
    ) -> dict[str, Any] | None:
        if motors is not None:
            self.hands[tick + self.jaw_delay] = (now, *motors)
        if capture:
            self.captures[tick + self.image_delay] = capture
        if hands := self.hands.pop(tick, None):
            self.feedback.hands(*hands)
        arrived = self.captures.pop(tick, None)
        if arrived is None:
            return None
        phase, reading, color, depth = arrived
        stamp = reading.root.ts
        observation: dict[str, Any] = {
            "sensor": "head",
            "phase": phase,
            "captured": stamp,
            "received": now,
        }
        try:
            observation["estimate"] = self.feedback.camera(
                stamp, phase, self.lens, reading.camera(self.mount, "survey"), color, depth
            )
        except ValueError as exc:
            observation["error"] = str(exc)
        return observation


def _at_receiver(program: PackingProgram | None) -> bool:
    # The live request for a carry view begins once the last step has
    # finished. Its registration stays active during the descent.
    return bool(
        program
        and PackingFeedback.receiving_view(program.phase)
        and (program.phase != "carry" or program.needs_camera)
    )


class _Sensors:
    """Only sensor drivers see the scene. The coordinator receives immutable observations."""

    def __init__(
        self,
        stack: ExitStack,
        env: PackingRun,
        feedback: PackingFeedback,
        *,
        extra_cameras: tuple[CameraConfig, ...] = (),
    ) -> None:
        plant, settings = env.plant, env.settings
        self.settings = settings
        self.backend = plant.backend
        self.rng = np.random.default_rng(settings.seed)
        body = next(part for part in plant.parts if isinstance(part, G1BodySim))
        self.low_state = BodyFeedback(stack, body, plant.backend)
        # Perturb calibration used by the localizer, never the rays acquired by the device.
        self.lidar_mount = g1_lidar_mount()
        if settings.lidar_mount_error:
            self.lidar_mount = settings.lidar_mount_error.apply(self.lidar_mount)
        self.odometry = SurveyOdometry(
            PositionICP(np.load(settings.survey, allow_pickle=False).astype(float)),
            settings.site.frame,
            self.lidar_mount,
            "workspace",
            registered=settings.heading == "registered",
        )
        model = plant.backend.model
        self.emitter = model.site("main/lidar").id
        torso = model.body_weldid[model.site_bodyid[self.emitter]]
        blind = set(np.flatnonzero(model.body_weldid == torso).tolist())
        self.lidar = sim_mid360(
            RayScene(model, plant.backend.data, (0, 3), blind), seed=settings.seed
        )
        head = next(
            part
            for part in plant.parts
            if isinstance(part, SimCameraModule) and part.config.sensor.depth
        )
        camera = head.camera_config(head.config.renderer_name)
        self.frame_id = camera.frame_id
        self.lens = CameraIntrinsics(
            width=camera.width,
            height=camera.height,
            fx=camera.fx,
            fy=camera.fy,
            cx=camera.cx,
            cy=camera.cy,
        )
        self.mount = simulated_head_mount(self.frame_id)
        if settings.head_mount_error:
            reported = settings.head_mount_error.apply(self.mount.transform().to_matrix())
            self.mount = self.mount.model_copy(
                update={
                    "origin_m": tuple(reported[:3, 3]),
                    "rotation_xyzw": tuple(Rotation.from_matrix(reported[:3, :3]).as_quat()),
                }
            )
        self.delivery = _Delivery(
            feedback,
            self.lens,
            self.mount,
            settings.pose_delay_ticks,
            settings.image_delay_ticks,
            settings.jaw_delay_ticks,
        )
        self.renderer = MujocoRenderer()
        stack.callback(self.renderer.close)
        self.renderer.load(plant.world, (camera, *extra_cameras))
        store = env.store
        self.scans = (
            store.stream("lidar", PointCloud2, codec="lcm") if settings.record_scans else None
        )
        self.color = store.stream("color", Image, codec="lcm") if settings.record_cameras else None
        self.depth = store.stream("depth", Image, codec="lcm") if settings.record_cameras else None
        self.joints = store.stream("joint_state", JointState, codec="lcm")
        self.imu = store.stream("imu", Imu, codec="lcm")
        self.root = store.stream("odometry", Odometry, codec="lcm")
        self.hand = {
            side: store.stream(f"{side}_motor_state", JointState, codec="lcm")
            for side in ("left", "right")
        }
        self.views = store.stream("observations", dict, codec="pickle")
        self.frames = 0
        self.rejected = 0
        self.fixes = 0

    def _scan(
        self, stamp: float, joints: JointState, imu: Imu, *, register_station: bool
    ) -> SurveyReading | None:
        # Ray acquisition is the only access to simulator coordinates. The
        # sensor returns points in its own optical frame to the tracker.
        data = self.backend.data
        points = self.lidar.cast(
            data.site_xpos[self.emitter],
            data.site_xmat[self.emitter].reshape(3, 3),
            int(POINT_RATE / 25),
        )
        if self.scans is not None:
            self.scans.append(PointCloud2.from_numpy(points, "main/lidar", stamp), ts=stamp)
        try:
            xyz = points.astype(float, copy=False)
            reading = self.odometry.observe(
                stamp, xyz, joints, imu, register_station=register_station
            )
        except ValueError as exc:
            self.views.append({"sensor": "lidar", "error": str(exc)}, ts=stamp)
            return None
        self.delivery.scan(reading, xyz, self.lidar_mount)
        self.fixes += 1
        self.root.append(reading.root, ts=stamp)
        return reading

    def _view(self, frame: WorldState, reading: SurveyReading) -> tuple[Image, Image]:
        stamp = reading.root.ts
        rgb, z = self.renderer.render(frame, (self.frame_id,))[self.frame_id]
        if z is None:
            raise ValueError("No depth from the onboard RGB-D sensor")
        settings = self.settings
        if settings.depth_sigma_m or settings.lost_depth or settings.depth_bias_m:
            z = (
                z + self.rng.normal(settings.depth_bias_m, settings.depth_sigma_m, z.shape)
            ).astype(np.float32)
            z[self.rng.random(z.shape) < settings.lost_depth] = 0
        color = Image(data=rgb, format=ImageFormat.RGB, frame_id=self.frame_id, ts=stamp)
        depth = Image(data=z, format=ImageFormat.DEPTH, frame_id=self.frame_id, ts=stamp)
        if self.color is not None and self.depth is not None:
            self.color.append(color, ts=stamp)
            self.depth.append(depth, ts=stamp)
        self.frames += 1
        return color, depth

    def publish(
        self, io: SteppedG1, frame: WorldState, tick: int, program: PackingProgram | None
    ) -> JointState:
        stamp = io.stamp
        joints, imu = self.low_state.read(frame, stamp)
        if self.settings.proprioception:
            joints, imu = self.settings.proprioception.apply(joints, imu, tick)
        self.joints.append(joints, ts=stamp)
        self.imu.append(imu, ts=stamp)
        fault = self.settings.interrupt
        reading = None
        if tick % 2 == 0 and not (fault == "lidar" and tick > _SETTLE + 50):
            reading = self._scan(stamp, joints, imu, register_station=_at_receiver(program))
        io.publish_sensors(joints, imu, self.delivery.odom(tick, reading))
        motors = io.hands(frame, measured=True)
        for side, motor in motors.items():
            self.hand[side].append(motor, ts=stamp)
        phase = program.phase if program else "start"
        offline = fault == "jaw" and phase in ("close", "lift", "move")
        needs_view = tick >= 56 if program is None else program.needs_camera
        capture = None
        if reading and tick % 6 == 0 and needs_view and not (fault == "depth" and tick > _SETTLE):
            capture = (phase, reading, *self._view(frame, reading))
        observed = self.delivery.publish(
            tick, stamp, None if offline else (motors["left"], motors["right"]), capture
        )
        if observed:
            self.rejected += int("error" in observed)
            self.views.append(observed, ts=observed["captured"])
        return joints


class _Routine:
    """Drive the normal ContextualSkills engine with a stepped 10 Hz observer.

    Wait at dispatch boundaries, so wall scheduling cannot insert motion between
    a receipt and its successor. No transition or success is synthesized here.
    """

    def __init__(self, stack: ExitStack, controller: ActionProvider, run_dir: Path) -> None:
        self.skills = ContextualSkills(routines=run_dir / "routines")
        self.skills._provider = controller
        for port in [*self.skills.inputs, *self.skills.outputs]:
            self.skills.set_transport(port, LocalTransport())
        stack.callback(self.skills.stop)
        self.run_id = ""
        self.routine_id = ""
        self._last: dict[str, Any] = {"state": "unstarted", "results": []}

    def start(self, item: str, goal: str) -> None:
        menu = ActionContext.model_validate(json.loads(self.skills.list_actions())["context"])
        # Waiting for a usable camera observation must not submit a failed job.
        menu.resolve(Action(verb="load", target=item), menu.revision)
        saved = self.skills.save_routine(
            "Load and deliver",
            [{"verb": "load", "target": item}, {"verb": "deliver", "target": goal}],
        )
        self.routine_id = saved["id"]
        self.run_id = self.skills.run_routine(self.routine_id, menu.revision)
        self._barrier()

    def cancel(self) -> None:
        self.skills.cancel_run(self.run_id)
        self._barrier()

    def _barrier(self, *, observe: bool = False) -> None:
        self._last = self.skills.step_run(self.run_id, observe=observe, timeout_s=2.0)

    def observe(self) -> dict[str, Any]:
        self._barrier(observe=True)
        return self.summary()

    def summary(self) -> dict[str, Any]:
        if not self.run_id:
            return dict(self._last)
        return {**self._last, "routine_id": self.routine_id}


class _Pilot:
    """One controller and routine for either fresh simulation or raw sensor replay."""

    def __init__(
        self,
        stack: ExitStack,
        site: PackingSite,
        path: Path,
        selected: str,
        run_dir: Path,
        control: BlueprintAtom,
        backend: MujocoBackend | None,
        *,
        register_heights: bool = False,
        anchor_runtime: Path | None = None,
    ) -> None:
        policy, _ = stack.enter_context(open_packing_candidate(path, anchor_runtime=anchor_runtime))
        # SteppedG1 ticks once for each 20 ms plant interval. The live
        # coordinator counts ten input pairs per tick instead.
        params = dict(control.kwargs, feedback_clock=None, feedback_decimation=1)
        # The stepped subject already owns sensor delivery and opens the frozen
        # bundle above. Use the same base coordinator without binding it twice.
        if not issubclass(control.module, G1Dex1MotorCoordinator):
            raise TypeError("This routine requires a pair of Dex1 grippers")
        if anchor_runtime is not None:
            params["tasks"] = [anchor_packing_task(anchor_runtime)]
        controller = G1Dex1MotorCoordinator(**params)
        io = SteppedG1(stack, backend, controller)
        stack.enter_context(patch("time.time", io.seconds))
        if backend is not None:
            backend.wall_origin_ns = round(io.stamp * 1e9)
        task = controller.get_task(params["tasks"][0].name)
        if not isinstance(task, (SonicDex1Task, AnchorPackingTask)):
            raise TypeError("Expected a packing control task with both Dex1 hands")
        feedback = PackingFeedback(
            site,
            register_heights=register_heights,
            scene_model=resolve_scene_model(path.parent, policy.perception_sha256),
        )
        actions = PackingActions(policy, selected, feedback)
        self.motion: PackingControl
        if isinstance(task, SonicDex1Task):
            reference = PackingReference(actions)
            self.motion = reference

            def advance(state: BodyState) -> None:
                reference.observe(state)
                target = reference.step(state.ts)
                if target is not None:
                    controller.body_target.transport.publish(target)

            stack.callback(controller.body_state.subscribe(advance))
        else:
            task.bind_packing(actions)
            self.motion = task
        task.arm()
        if isinstance(task, AnchorPackingTask):
            task.activate()
        self.task = task
        self.io = io
        self.feedback = feedback
        self.routine = _Routine(stack, self.motion, run_dir)
        self.withdrawn_at: int | None = None

    @property
    def program(self) -> PackingProgram | None:
        current = self.motion.execution.program if self.motion.execution else None
        if current is not None and not isinstance(current, PackingProgram):
            raise ValueError("Another program replaced the packing task")
        return current

    def request(self, tick: int, interrupt: str | None = None) -> MotorCommandArray:
        io, task, routine = self.io, self.task, self.routine
        roles = self.feedback.site.roles
        if tick < _SETTLE // 2:
            for hand in (
                io.coordinator.left_gripper_command,
                io.coordinator.right_gripper_command,
            ):
                hand.transport.publish(Float32(data=1.0))
        if not routine.run_id and tick >= _SETTLE:
            try:
                routine.start(roles.item, roles.destination)
            except ValueError as exc:
                if tick >= _SETTLE + 40 or routine.routine_id:
                    raise ValueError(f"Admission blocked: {exc}") from exc
        if tick == _SETTLE + 75 and routine.run_id:
            if interrupt == "cancel":
                routine.cancel()
            if interrupt == "stop":
                task.stop_motion()
        # Cancel only after entering the five-point walk. The orchestrator owns
        # cancellation, including its acknowledgement before the next request.
        if (
            interrupt == "cancel_carry"
            and routine.run_id
            and self.motion.execution is not None
            and self.motion.execution.running
            and self.motion.execution.program.phase == "carry"
        ):
            routine.cancel()
        # A stepped simulation has no wall-time interval between samples.
        # Complete the previous inference before advancing the policy clock.
        if isinstance(task, SonicDex1Task):
            task._policy.wait_for_planner()
        command = io.tick()
        if task.fault_reason or command is None:
            if routine.run_id:
                routine.observe()
            raise ValueError(task.fault_reason or "No motor command")
        return command

    def reference(self) -> dict[str, Any]:
        """Capture the measured state, requested task pose, and actual controller inputs.

        Values are in the calibrated task odometry frame. Slot ordering comes from
        the model. The six measured body poses are inferred from the sensors.
        """
        task = self.task
        assert self.motion.packing is not None
        execution = self.motion.execution
        trace: dict[str, Any] = {
            "phase": execution.program.phase if execution else "settle",
            "corrected": bool(execution and execution.corrected),
            "root_ts": task.odom.ts if task.odom else None,
            "mode": None,
        }
        # Cancellation preserves the program phase for the action receipt.
        # The controller has already switched to its hold at that point.
        # Keep the stage name for diagnosis, independent of drive commands.
        if execution and execution.state == "cancelled":
            trace["cancelled_from"] = trace["phase"]
            trace["phase"] = "cancelled"
        if self.motion.packing.tracking is not None:
            reference, measured = self.motion.packing.tracking
            trace.update(
                mode=reference.mode,
                offsets=(0,),
                planner_command=self.motion.drive.copy(),
                target_m=reference.positions.copy(),
                target_wxyz=reference.orientations.copy(),
                measured_m=measured.positions.copy(),
                measured_wxyz=measured.orientations.copy(),
            )
            if isinstance(task, SonicDex1Task):
                trace["sonic_wire17"] = task.wire.copy()
            elif task.motion is not None:
                trace.update(
                    anchor_window_m=task.motion.positions.copy(),
                    anchor_window_wxyz=task.motion.orientations.copy(),
                )
        return trace

    def result(self, tick: int) -> dict[str, Any] | None:
        if self.routine.run_id and tick % 5 == 0:
            status = self.routine.observe()
            if status["state"] == "succeeded":
                # Keep the controller, physics and independent audit running for
                # five more seconds after the final action receipt.
                if self.withdrawn_at is None:
                    self.withdrawn_at = tick
                if tick - self.withdrawn_at < 5 * 50:
                    return None
            if status["state"] != "running":
                return status
        return None


class PackingSubjectConfig(SubjectConfig):
    candidate: Path | None = None
    anchor_runtime: Path | None = None


class PackingSubject(EvalSubject):
    """Run a packaged policy through the skill, coordinator, body and two simulated hands."""

    config: PackingSubjectConfig
    _selected: str | None = None

    def preflight(self, environment: Environment) -> None:
        if not isinstance(environment, PackingEnvironment) or self.config.modules:
            raise ValueError("This subject requires the isolated packing environment")
        path = self.config.candidate
        if not path or path.suffix != ".zip" or not path.is_file():
            raise ValueError("Select a frozen packing candidate ZIP")
        selected = digest(path)
        if self._selected and selected != self._selected:
            raise ValueError("Packing candidate changed between cases")
        self._selected = selected

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        if not isinstance(env, PackingRun):
            raise TypeError("PackingSubject requires a PackingRun")
        deadline = time.monotonic_ns() + int(timeout_s * 1e9)
        path = self.config.candidate
        if not path or digest(path) != self._selected:
            raise ValueError("Select the exact preflighted candidate")
        with ExitStack() as stack:
            pilot = _Pilot(
                stack,
                env.settings.observed_site,
                path,
                self._selected,
                run_dir,
                env.plant.control,
                env.plant.backend,
                register_heights=env.settings.register_heights,
                anchor_runtime=self.config.anchor_runtime,
            )
            env.initialize(
                pilot.task.default_q,
                self._selected,
                anchor=isinstance(pilot.task, AnchorPackingTask),
            )
            sensors = _Sensors(stack, env, pilot.feedback)
            controller = pilot.io.coordinator
            if env.settings.record_cameras and env.settings.record_scans:
                for side, port in (
                    ("left", controller.left_dex1_joint_state),
                    ("right", controller.right_dex1_joint_state),
                ):
                    fingers = env.store.stream(f"{side}_fingers", JointState, codec="lcm")
                    stack.callback(port.transport.subscribe(fingers.append))
                env.store.stream("calibration", dict, codec="pickle").append(
                    {
                        "head": sensors.mount.model_dump(mode="json"),
                        "intrinsics": sensors.lens.model_dump(mode="json"),
                        "lidar": sensors.lidar_mount,
                        "site": pilot.feedback.site.model_dump(mode="json"),
                        "heading": env.settings.heading,
                        "plant": env.settings.plant,
                        "register_heights": env.settings.register_heights,
                        "candidate": self._selected,
                        "pose_delay_ticks": env.settings.pose_delay_ticks,
                        "image_delay_ticks": env.settings.image_delay_ticks,
                        "jaw_delay_ticks": env.settings.jaw_delay_ticks,
                    },
                    ts=pilot.io.stamp,
                )
            records = env.store.stream("policy_command_record", PolicyCommandRecord, codec="pickle")
            stack.callback(
                controller.policy_command_record.subscribe(
                    lambda record: records.append(record, ts=record.ts)
                )
            )
            failure = self._trial(env, pilot, sensors, deadline)
            evidence = pilot.routine.summary()
            # Record the policy and files actually opened by the running task.
            # Timing in the stepped subject comes from the unpatched ns clock.
            state = pilot.task.status()
            if isinstance(pilot.task, AnchorPackingTask):
                paths = tuple(
                    pilot.task.runtime / file
                    for file in (*ANCHOR_FILES, "anchor-planner", "anchor-offline-policy")
                )
            else:
                paths = (
                    pilot.task.config.encoder_onnx,
                    pilot.task.config.decoder_onnx,
                    pilot.task.config.planner_onnx,
                )
            evidence["controller"] = {
                "task": type(pilot.task).__qualname__,
                "module": type(pilot.task).__module__,
                "models": {str(path): digest(path) for path in paths},
                **{
                    name: state.get(name)
                    for name in (
                        "policy",
                        "replans",
                        "reference",
                        "sonic_pipeline",
                        "command_interface",
                        "gain_owner",
                        "control_state",
                        "model",
                        "reference_source",
                        "trajectory",
                        "action_norm",
                        "traj_frame",
                        "traj_frames_total",
                        "encoder_obs_dim",
                        "upper_body_active",
                        "webxr",
                        "fault_reason",
                    )
                },
            }
            evidence.update(
                heading_correction_rad=sensors.odometry.heading_correction_rad,
                lidar_fixes=sensors.fixes,
                head_frames=sensors.frames,
                rejected_views=sensors.rejected,
            )
            if survey := pilot.feedback.survey:
                evidence["worktops"] = {
                    "measurements_m": survey.windows,
                    "failure": survey.failure,
                    "confirmed": survey.result is not None,
                }
            metrics = env.finish(failure, evidence)
        result = TrajectoryBuilder(inputs, name="PackingSubject")
        result.step(
            message=json.dumps(metrics),
            request=env.artifacts["manifest"],
            response=env.artifacts["metrics"],
        )
        return result.build("timeout" if failure == "evaluation wall-clock deadline" else "answer")

    @staticmethod
    def _trial(
        env: PackingRun,
        pilot: _Pilot,
        sensors: _Sensors,
        deadline: int,
        *,
        max_ticks: int = _MAX_TICKS,
    ) -> str | None:
        plant, settings = env.plant, env.settings
        backend = plant.backend
        commands = env.store.stream("motor_command", MotorCommandArray, codec="lcm")
        poses = env.store.stream("poses", dict, codec="pickle")
        references = env.store.stream("reference", dict, codec="pickle")
        io, task = pilot.io, pilot.task
        requests = env.store.stream("gripper_commands", dict, codec="pickle")
        for tick in range(max_ticks):
            if time.monotonic_ns() >= deadline:
                return "evaluation wall-clock deadline"
            begin = time.monotonic_ns()
            frame = backend.frame()
            stamp = wall_stamp(frame)
            if stamp is None:
                return "missing sensor timestamp"
            io.stamp = stamp
            feedback = sensors.publish(io, frame, tick, pilot.program)
            control = time.monotonic_ns()
            try:
                command = pilot.request(tick, settings.interrupt)
            except ValueError as exc:
                return str(exc)
            # Capture posture in the grader only. No observation or early
            # termination consults a true root pose, prop or contact.
            applying = time.monotonic_ns()
            trace = pilot.reference()
            phase = trace["phase"]
            env.audit.drives.preview(feedback, command)
            env.audit.phase = phase
            data = backend.data
            row: dict[str, Any] = {
                "frame": tick,
                "sim_time": float(data.time),
                "phase": phase,
                "qpos": data.qpos.copy(),
                "qvel": data.qvel.copy(),
            }
            delay = settings.delay_steps if tick else 0
            if delay:
                backend.advance(delay, on_substep=env.audit.observe)
            row["fingers"] = io.write_hands(
                required=any(task.can_command_gripper(g.name) for g in task.grippers)
            )
            backend.advance(10 - delay, [body_command(command)], on_substep=env.audit.observe)
            row["applied"] = data.ctrl.copy()
            row["timing_ms"] = {
                "sensors": (control - begin) * 1e-6,
                "control": (applying - control) * 1e-6,
                "simulation": (time.monotonic_ns() - applying) * 1e-6,
            }
            references.append(trace, ts=io.stamp)
            poses.append(row, ts=io.stamp)
            commands.append(command, ts=io.stamp)
            requests.append(row["fingers"], ts=io.stamp)
            if status := pilot.result(tick):
                if settings.interrupt:
                    return f"{settings.interrupt} challenge: {status['detail']}"
                return None if status["state"] == "succeeded" else str(status["detail"])
        return "routine exceeded simulated time"


def _restore_clock(stamp: float, *messages: JointState | Imu | Image | PointCloud2) -> None:
    """Recover the original shared capture time from the recording index.

    Integer sec/nsec encoding can truncate one nanosecond. That changes which
    side of a control deadline an otherwise simultaneous odometry fix falls on.
    A real mismatch is invalid input, never a reason to freshen a measurement.
    """
    for message in messages:
        if not abs(message.ts - stamp) <= 1.01e-9:
            raise ValueError("Sensor timestamp disagrees with capture time")
        message.ts = stamp


def replay_sensors(
    store: Store,
    candidate: Path,
    survey: Path,
    *,
    expected_failure: str | None = None,
    anchor_runtime: Path | None = None,
) -> dict[str, Any]:
    """Run the exact installed pilot from raw sensors, with no simulation or command sink.

    Input is a trusted, closed recording. The only other files needed are the
    reviewed survey, bundle and its selected scene model. Never open recorded
    odometry, poses, estimates, contacts, observations, metrics or the compiled
    model. Only after producing a request, compare its outputs and the
    corresponding tracker window.
    The default requires success. To verify a refusal or a failed action,
    supply its exact terminal reason. This expectation never enters control.
    External interrupts and incomplete recordings cannot be inferred.
    """
    PointCloud2.lcm_warmup()
    sources = (
        "joint_state",
        "imu",
        "lidar",
        "left_motor_state",
        "right_motor_state",
        "left_fingers",
        "right_fingers",
        "depth",
        "color",
        "motor_command",
        "gripper_commands",
        "reference",
    )
    (metadata,) = store.streams["calibration"]
    config = metadata.data
    selected = digest(candidate)
    site = PackingSite.model_validate(config["site"])
    if config["candidate"] != selected or digest(survey) != site.survey_sha256:
        raise ValueError("Recording requires its original bundle and surveyed map")
    lens = CameraIntrinsics.model_validate(config["intrinsics"])
    mount = Registration.model_validate(config["head"])
    tracking = SurveyOdometry(
        PositionICP(np.load(survey, allow_pickle=False).astype(float)),
        site.frame,
        config["lidar"],
        "workspace",
        registered=config["heading"] == "registered",
    )
    checks = images = scans = windows = corrections = 0
    with ExitStack() as stack:
        streams = {key: iter(store.streams[key]) for key in sources}
        for stream in streams.values():
            if callable(close := getattr(stream, "close", None)):
                stack.callback(close)
        folder = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        pilot = _Pilot(
            stack,
            site,
            candidate,
            selected,
            folder,
            surveyed_assembly(plant=config.get("plant", "standard"))[1],
            None,
            register_heights=config.get("register_heights", False),
            anchor_runtime=anchor_runtime,
        )
        io = pilot.io
        delivery = _Delivery(
            pilot.feedback,
            lens,
            mount,
            config.get("pose_delay_ticks", 0),
            config.get("image_delay_ticks", 0),
            config.get("jaw_delay_ticks", 0),
        )

        def read(name: str) -> Any:
            sample = next(streams[name], None)
            if sample is None or abs(sample.ts - io.stamp) > 1e-6:
                raise ValueError(f"{name} missing or out of sequence at {io.stamp}")
            return sample.data

        def finish(state: str, reason: str | None = None) -> dict[str, Any]:
            if reason != expected_failure or (state == "succeeded") != (reason is None):
                raise ValueError(f"Unexpected routine result: {state}, {reason}")
            if any(next(stream, None) is not None for stream in streams.values()):
                raise ValueError("Routine did not exhaust the sensor recording")
            result: dict[str, Any] = {
                "commands": checks,
                "tracker_windows": windows,
                "corrections": corrections,
                "scans": scans,
                "views": images,
                "heading_correction_rad": tracking.heading_correction_rad,
                "state": state,
                "candidate_sha256": selected,
            }
            if reason is not None:
                result["failure"] = reason
            if measured := pilot.feedback.survey:
                result["worktops_m"] = measured.windows
            return result

        for tick, row in enumerate(streams["joint_state"]):
            if tick >= _MAX_TICKS or abs(row.ts - metadata.ts - tick / 50) > 1e-6:
                raise ValueError("Missing or repeated low-state sample")
            stamp = io.stamp = row.ts

            joints, imu = row.data, read("imu")
            _restore_clock(stamp, joints, imu)
            reading = None
            if tick % 2 == 0:
                cloud = read("lidar")
                _restore_clock(stamp, cloud)
                scans += 1
                try:
                    points = cloud.points_f32().astype(float)
                    reading = tracking.observe(
                        stamp, points, joints, imu, register_station=_at_receiver(pilot.program)
                    )
                except ValueError:
                    # An invalid registration withholds odometry here just as in the trial.
                    reading = None
            if reading is not None:
                delivery.scan(reading, points, config["lidar"])
            io.publish_sensors(joints, imu, delivery.odom(tick, reading))
            io.recorded_hands(read("left_fingers"), read("right_fingers"))
            motors = read("left_motor_state"), read("right_motor_state")
            capture = None
            program = pilot.program
            if reading and tick % 6 == 0 and (program.needs_camera if program else tick >= 56):
                color, depth = read("color"), read("depth")
                _restore_clock(stamp, color, depth)
                images += 1
                capture = (program.phase if program else "start", reading, color, depth)
            delivery.publish(tick, stamp, motors, capture)
            try:
                command = pilot.request(tick)
            except ValueError as exc:
                if not expected_failure:
                    raise
                return finish(pilot.routine.summary()["state"], str(exc))
            fingers = io.write_hands(
                required=any(pilot.task.can_command_gripper(g.name) for g in pilot.task.grippers)
            )
            if command.lcm_encode() != read("motor_command").lcm_encode() or fingers != read(
                "gripper_commands"
            ):
                raise ValueError(f"Recorded sensor inputs changed the issued drive at tick {tick}")
            trace = pilot.reference()
            recorded = read("reference")
            if trace.keys() != recorded.keys() or any(
                not np.array_equal(trace[key], recorded[key]) for key in trace
            ):
                raise ValueError(
                    f"Recorded sensor inputs changed the tracker window at tick {tick}"
                )
            windows += int(trace["mode"] is not None)
            corrections += int(trace["corrected"])
            checks += 1
            if status := pilot.result(tick):
                reason = None if status["state"] == "succeeded" else str(status["detail"])
                return finish(status["state"], reason)
    raise ValueError("Incomplete sensor recording")
