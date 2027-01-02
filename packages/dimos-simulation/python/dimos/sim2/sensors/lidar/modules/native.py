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

"""sim2's lidar: dimos-sim2-lidar as a NativeModule, a Rust WorldMirror kept from the simulator's world stream, its scan pattern's sweeps cast on Embree with no PyO3."""

from typing import Any, ClassVar

import numpy as np
from pydantic import Field

from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import Mount
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import when_scene_modules_started
from dimos.sim2.devices import meeting, on_mount, when_native_world_loaded
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.sim2.sensors.lidar.airy import AiryScan
from dimos.sim2.sensors.lidar.config import LidarConfig, UniformScan
from dimos.sim2.sensors.lidar.mid360 import Mid360Scan
from dimos.sim2.sensors.lidar.modules.lidar import LidarDeviceConfig, SimLidarDevice
from dimos.sim2.sensors.lidar.returns import response_fields
from dimos.sim2.sensors.lidar.scene_export import export_scene_cache
from dimos.sim2.sensors.sampling import simulator_step
from dimos.simulation.sensors.airy.pattern import AZIMUTH_STEPS, BEAMS, FRAME_RATE, AiryPattern
from dimos.simulation.sensors.mid360.pattern import CHANNELS, POINT_RATE, Mid360Pattern
from dimos.simulation.sim_world.body import COLLISION_GROUP, SCENE_VISUAL_GROUP
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def airy_pattern_fields() -> dict[str, Any]:
    """Sim2LidarNativeConfig's airy_* fields: each beam's elevation and azimuth offset (radians), read off AiryPattern's first azimuth step."""
    first = AiryPattern().directions(0, BEAMS)
    return {
        "airy_elevation": tuple(
            float(e) for e in np.arctan2(first[:, 2], np.hypot(first[:, 0], first[:, 1]))
        ),
        "airy_azimuth_offset": tuple(float(a) for a in np.arctan2(-first[:, 1], first[:, 0])),
        "airy_azimuth_steps": AZIMUTH_STEPS,
        "airy_frame_rate": FRAME_RATE,
    }


_AIRY = airy_pattern_fields()


class Sim2LidarNativeConfig(NativeModuleConfig):
    source_dir: str | None = "packages/dimos-simulation/crates/dimos-sim2-lidar"
    executable: str = "result/bin/sim2_lidar"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-sim2-lidar"
    stdin_config: bool = True

    # The Airy's own tf frame (not the robot root): what casts the sweep and what the raw cloud is stamped in.
    lidar_frame: str
    # The world-registered truth cloud's frame; rename for a stack whose world frame is called otherwise (e.g. map).
    world_frame_id: str = "world"
    # Sweeps a second; the Airy's native rate.
    scan_hz: float
    # The rate the body's pose is held at within a sweep; raise it to match a faster controller step.
    motion_hz: float
    # Nearer returns than this are dropped (the Airy's blind range).
    min_range: float
    # Farther returns than this are dropped outright; the reflectivity-scaled detection range below can only be nearer.
    max_range: float
    # The noise RNG's seed, for a reproducible sweep.
    seed: int = 0
    # Range noise (m) at zero range; 0 for an exact ray, e.g. a parity check.
    noise_floor_m: float
    # Range noise (m) added per metre of range.
    noise_per_m: float
    # How steeply range noise grows as a ray grazes a surface; 1 for a plain 1/cos falloff.
    incidence_exponent: float
    # The grazing incidence cosine below which range noise stops growing; raise it to calm grazing returns.
    min_cos_incidence: float = 0.05
    # Incidence angles (degrees) a return's keep probability is interpolated over; must match incidence_p_return's length.
    incidence_deg: tuple[float, ...]
    # Each incidence_deg angle's probability a hit still returns (datasheet grazing dropout); all 1.0 disables it.
    incidence_p_return: tuple[float, ...]
    # The range (m) a target of reference_reflectivity returns at; pair with default_reflectivity for a brighter scene, or set equal to max_range with reference_reflectivity == default_reflectivity to disable reflectivity scaling (dimos.sim2.sensors.lidar.returns.response_fields does this for a ReturnModel whose own reference_range_m is None).
    reference_range_m: float
    # The reflectivity reference_range_m was measured at (the datasheet's target, usually 0.1).
    reference_reflectivity: float
    # The reflectivity of surfaces the scene gives none; raise for a brighter scene (concrete/asphalt/painted walls are 0.1-0.4 at 905 nm).
    default_reflectivity: float
    # A sweep whose held pose is older than this (ns) is dropped rather than cast stale; raise it for a slower-posting simulator.
    max_pose_gap_ns: int = 10_000_000
    # Whether to also publish the privileged world-frame truth cloud: never wire this to a lidar-inertial estimator.
    publish_truth: bool = False
    # The scan pattern: "airy" (the RoboSense Airy's beam table), "mid360" (a Livox Mid-360's fitted pattern, the mid360_* fields) or "uniform" (a plain test pattern, the uniform_* fields); lidar_fields() sets these from a LidarConfig's pattern.
    pattern: str = "airy"
    # Every keep_every-th azimuth step (airy) or group of four firings (mid360) is cast; lower it for a denser sweep at more CPU, raise it to spare a slower machine.
    keep_every: int = 1
    # The uniform pattern's rays a sweep and the elevations (radians) they cycle through.
    uniform_rays_per_scan: int = 720
    uniform_elevations: tuple[float, ...] = (-0.65, -0.3, 0.0, 0.15)
    # The Airy's beam table (airy_pattern_fields() reads it from dimos.simulation.sensors.airy): each beam's elevation and azimuth offset (radians), azimuth steps a turn, turns a second.
    airy_elevation: tuple[float, ...] = _AIRY["airy_elevation"]
    airy_azimuth_offset: tuple[float, ...] = _AIRY["airy_azimuth_offset"]
    airy_azimuth_steps: int = _AIRY["airy_azimuth_steps"]
    airy_frame_rate: float = _AIRY["airy_frame_rate"]
    # The Mid-360 pattern's firings a second and channels fired round-robin, its rotor frequencies (Hz), each harmonic's rotor orders and its four channels' complex x, y, z coefficients (mid360_pattern_fields() reads them from a calibration).
    mid360_point_rate: float = POINT_RATE
    mid360_channels: int = CHANNELS
    mid360_freq_fast: float = 0.0
    mid360_freq_slow: float = 0.0
    mid360_fast_orders: tuple[int, ...] = ()
    mid360_slow_orders: tuple[int, ...] = ()
    mid360_coefs_re: tuple[float, ...] = ()
    mid360_coefs_im: tuple[float, ...] = ()
    # The simulator's step in nanoseconds: a sample's sequence counts its steps, so this must match the simulator's dt_ns; 0 reads it from the simulator at start.
    sim_step_ns: int = 0
    # A scene_export.export_scene_cache file to cast on; empty: exported at start from the simulator's own world.
    scene_cache: str = ""
    # The bodies the scene leaves out: the lidar's housing and its robot's links (a real Airy's cloud has the body cut out).
    excluded_bodies: tuple[str, ...] = ()
    # Cast export_scene_cache's colliders instead of its optical surfaces; Python-only (excluded from the stdin JSON), since it only picks a cast_group before exporting.
    collider_cast: bool = Field(default=False, exclude=True)


class Sim2LidarNative(NativeModule):
    """Subscribes to the simulator's world stream and publishes each sweep on ``lidar`` (points in the lidar's frame) and, with publish_truth, its world-registered truth on ``pointcloud``."""

    config: Sim2LidarNativeConfig
    # Ready once the process has loaded its scene cache: the world starts only then (SimulatedSensorSpec).
    ready_when_started: ClassVar[bool] = False
    world: In[WorldState]
    lidar: Out[PointCloud2]
    pointcloud: Out[PointCloud2]
    # The process's one message once it has tried to load its scene cache.
    lidar_loaded: Out[Bool]
    _loaded_world = False

    @rpc
    def has_loaded_world(self) -> bool:
        return self._loaded_world

    def _on_loaded_world(self) -> None:
        self._loaded_world = True
        self.announce_ready()

    @rpc
    def start(self) -> None:
        # Heard before the process launches, so its one message cannot be missed.
        when_native_world_loaded(self, self.lidar_loaded, self._on_loaded_world, self._fail)
        if self.config.scene_cache:
            super().start()
            return
        # The simulator's world exists only once it has started, so the process launches from there.
        Module.start(self)
        when_scene_modules_started(self, self._launch_on_world, self._fail)

    def _launch_on_world(self, modules: list[Any]) -> None:
        try:
            worlds = meeting(SimulatedWorldSpec, modules)
            if len(worlds) != 1:
                raise ValueError(f"a native lidar casts one simulator's world, found {len(worlds)}")
            self.config.sim_step_ns = simulator_step(self.config.sim_step_ns or None, worlds)
            scene = UsdModel.from_layer(worlds[0].get_world_usd())
            excluded = self.config.excluded_bodies
            if self.config.lidar_frame not in excluded:
                excluded = (*excluded, self.config.lidar_frame)
                self.config.excluded_bodies = excluded
            cast_group = COLLISION_GROUP if self.config.collider_cast else SCENE_VISUAL_GROUP
            self.config.scene_cache = str(
                export_scene_cache(scene, excluded, cast_group=cast_group)
            )
            # NativeModule.start would start Module again, so its launch steps run here.
            self._prepare_native()
            topics = self._collect_topics()
            self._launch(self._argv(topics), self._stdin_blob(topics))
        except Exception as error:
            self._fail(error)

    def _fail(self, error: BaseException) -> None:
        logger.error("Native lidar failed to start", error=repr(error), exc_info=True)
        self._events.publish("module_crashed", error=error)


def mid360_pattern_fields(pattern: Mid360Pattern) -> dict[str, Any]:
    """Sim2LidarNativeConfig's mid360_* fields for a fitted Mid-360 pattern: each harmonic's rotor orders and its channels' complex coefficients, as Mid360Pattern.directions sums them."""
    return {
        "mid360_point_rate": pattern.point_rate,
        "mid360_channels": CHANNELS,
        "mid360_freq_fast": pattern.freq_fast,
        "mid360_freq_slow": pattern.freq_slow,
        "mid360_fast_orders": tuple(int(m) for m in pattern.fast_orders),
        "mid360_slow_orders": tuple(int(q) for q in pattern.slow_orders),
        "mid360_coefs_re": tuple(float(x) for x in pattern.coefficients.real.ravel()),
        "mid360_coefs_im": tuple(float(x) for x in pattern.coefficients.imag.ravel()),
    }


def _pattern_fields(pattern: object) -> dict[str, Any]:
    if isinstance(pattern, AiryScan):
        return {"pattern": "airy", "keep_every": pattern.keep_every}
    if isinstance(pattern, Mid360Scan):
        return {
            "pattern": "mid360",
            "keep_every": pattern.downsample,
            **mid360_pattern_fields(pattern.pattern),
        }
    if isinstance(pattern, UniformScan):
        return {
            "pattern": "uniform",
            "uniform_rays_per_scan": pattern.rays_per_scan,
            "uniform_elevations": tuple(pattern.elevations),
        }
    raise TypeError(f"the native lidar casts no {type(pattern).__name__} pattern")


def inert_response(range_std: float, max_range: float) -> dict[str, Any]:
    """The falloff fields of a lidar with no return model: every hit out to max_range returns, with Gaussian range noise of range_std (m)."""
    return dict(
        noise_floor_m=range_std,
        noise_per_m=0.0,
        incidence_exponent=0.0,
        incidence_deg=(0.0,),
        incidence_p_return=(1.0,),
        reference_range_m=max_range,
        reference_reflectivity=1.0,
        default_reflectivity=1.0,
    )


def lidar_fields(sensor: LidarConfig) -> dict[str, Any]:
    """Sim2LidarNativeConfig's fields for ``sensor`` but its frame: its pattern, rates, ranges, returns and exclusions."""
    response = sensor.response() if sensor.response is not None else None
    model = None if response is None else response.model
    # A return model's blind and farthest range bound the sensor's own.
    min_range = sensor.min_range if model is None else max(sensor.min_range, model.blind_range)
    max_range = sensor.max_range if model is None else min(sensor.max_range, model.max_range)
    return {
        "world_frame_id": sensor.world_frame_id,
        "scan_hz": sensor.scan_hz,
        "motion_hz": sensor.motion_hz,
        "min_range": min_range,
        "max_range": max_range,
        "seed": sensor.seed,
        "max_pose_gap_ns": sensor.max_pose_gap_ns,
        "publish_truth": sensor.publish_truth,
        "excluded_bodies": tuple(sensor.excluded_bodies),
        **_pattern_fields(sensor.pattern()),
        **(
            inert_response(sensor.range_std, max_range) if model is None else response_fields(model)
        ),
    }


def native_lidar(
    mount: Mount,
    sensor: LidarConfig,
    *,
    instance_name: str = "lidar",
    usd: UsdModel | None = None,
    **overrides: Any,
) -> Blueprint:
    """A lidar on ``mount``: a SimLidarDevice mounting its USD (``usd``, else one rigid frame) and the Sim2LidarNative that casts ``sensor``'s sweeps from that frame, both under the mount's name as attach() puts one module; ``overrides`` set any Sim2LidarNativeConfig field."""
    device_kwargs: dict[str, Any] = {"instance_name": instance_name, "sensor": sensor}
    if usd is not None:
        device_kwargs["usd"] = usd
    atom = SimLidarDevice.attach(mount, **device_kwargs).blueprints[0]
    described = LidarDeviceConfig.model_validate(atom.kwargs).sensor
    caster = Sim2LidarNative.blueprint(
        instance_name=f"{instance_name}_caster",
        lidar_frame=SimLidarDevice.frame_ids_of(atom)[described.frame_id],
        **{**lidar_fields(described), **overrides},
    ).remappings([(Sim2LidarNative, "world", "observations")])
    device = SimLidarDevice.blueprint(attached_to=mount.name, **device_kwargs)
    return on_mount(autoconnect(device, caster).solidify(), mount)
