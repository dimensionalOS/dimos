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

"""In-process C ABI for SimModule. Only scene preparation is engine specific."""

from collections.abc import Mapping
from importlib.metadata import distribution
from pathlib import Path
from typing import Any, cast

import cbor2
from cffi import FFI
import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.state import BODY_WIDTH, body_state, entity_id
from dimos.sim2.utils.devices import SimulatedRobot, validate

# Parse the same declarations that a plugin includes. CFFI supplies stdint.h.
ffi = FFI()
_header = (Path(__file__).parent / "abi" / "sim2.h").read_text()
ffi.cdef(
    "\n".join(
        line
        for line in _header.splitlines()
        if not line.startswith("#") and line not in {'extern "C" {', "}"}
    )
)


def _text(ptr: Any) -> str:
    return cast("bytes", ffi.string(ptr)).decode()


def _check(error: Any) -> None:
    if error != ffi.NULL:
        raise ValueError(_text(error))


def _names(group: Any) -> tuple[str, ...]:
    return tuple(_text(group.items[i]) for i in range(group.count))


def _blob(data: bytes | NDArray[np.uint8]) -> tuple[Any, int]:
    return ffi.from_buffer("const uint8_t[]", data), len(data)


class NativeBackend:
    """Load any library implementing sim2.h. One handle per SimModule instance."""

    def __init__(self, library: Path) -> None:
        self._lib = cast("Any", ffi.dlopen(str(library)))
        version = self._lib.s2_version()
        if version != self._lib.S2_ABI_VERSION:
            raise ValueError(f"sim2 ABI {version}, expected {self._lib.S2_ABI_VERSION}")
        self._world = ffi.NULL
        self._devices: list[SimulatedRobot] = []
        self._rates: Mapping[str, float] = {}

    def configure_mounts(
        self, devices: list[SimulatedRobot], object_contact_rates: Mapping[str, float]
    ) -> None:
        validate(devices)
        self._devices = devices
        self._rates = object_contact_rates

    def _prepare(
        self, scene: UsdModel, dt_ns: int, gravity_world: tuple[float, float, float]
    ) -> tuple[bytes | NDArray[np.uint8], bytes]:
        """Raw USD plugins need no engine-specific preparation."""
        return b"", b""

    def load(
        self, scene: UsdModel, dt_ns: int, gravity_world: tuple[float, float, float] = (0, 0, -9.81)
    ) -> None:
        model, metadata = self._prepare(scene, dt_ns, gravity_world)
        devices = [
            dict(
                robot_id=d.robot_id,
                usd=d.model.usd,
                asset_root=str(d.model.asset_root or ""),
                held_until_commanded=d.held_until_commanded,
                odom_frame=d.odom_frame,
                free=d.free,
                contact_rate_hz=d.contact_rate_hz,
            )
            for d in self._devices
        ]
        mounts = cbor2.dumps(dict(devices=devices, object_contact_rates=dict(self._rates)))
        # Retain all backing buffers until s2_load has consumed them.
        inputs = (
            ffi.new("char[]", scene.usd.encode()),
            ffi.new("char[]", str(scene.asset_root or "").encode()),
            dt_ns,
            gravity_world,
            _blob(mounts),
            _blob(model),
            _blob(metadata),
        )
        world = ffi.new("S2World **")
        layout: Any = ffi.new("S2Layout *")
        _check(self._lib.s2_load(ffi.new("S2Scene *", inputs), world, layout))
        self.close()
        self._world = ffi.gc(world[0], self._lib.s2_close)
        self.body_ids = _names(layout.bodies)
        self.joint_ids = _names(layout.joints)
        self.driven_joint_ids = _names(layout.driven)
        self.root_ids = _names(layout.roots)
        count = len(self.body_ids)
        self._bodies = ffi.new("S2Body[]", count)
        self._rows = np.frombuffer(ffi.buffer(self._bodies), dtype=np.float64).reshape(
            count, BODY_WIDTH
        )
        self._selection: tuple[str, ...] | None = None
        self._entries = ffi.new("const S2Entry **")
        self._count = ffi.new("uint32_t *")

    def read_bodies(self) -> list[BodyState]:
        _check(self._lib.s2_read_bodies(self._world, self._bodies, len(self.body_ids)))
        return [body_state(path, row) for path, row in zip(self.body_ids, self._rows, strict=True)]

    def read_joints(self, joint_ids: tuple[str, ...]) -> list[JointState]:
        if joint_ids != self._selection:
            self._entities = tuple(map(entity_id, joint_ids))
            self._ids = ffi.new("int64_t[]", self._entities)
            self._joints = ffi.new("S2Joint[]", len(joint_ids))
            self._selection = joint_ids
        _check(self._lib.s2_read_joints(self._world, self._ids, self._joints, len(joint_ids)))
        return [
            JointState(
                entity_id=identity, position=row.position, velocity=row.velocity, effort=row.effort
            )
            for identity, row in zip(self._entities, self._joints, strict=True)
        ]

    def read_cbor_observations(self, acquired_at_wall_ns: int) -> list[CborObservation]:
        _check(self._lib.s2_read_cbor(self._world, acquired_at_wall_ns, self._entries, self._count))
        result = []
        for i in range(self._count[0]):
            entry = self._entries[0][i]
            value = ffi.buffer(entry.value.data, entry.value.size)[:]
            result.append(
                CborObservation(
                    entity_id=entry.entity_id,
                    key=_text(entry.key),
                    value=value,
                    value_length=len(value),
                )
            )
        return result

    def apply_action(
        self, joint_commands: list[JointCommand], cbor_commands: list[CborCommand]
    ) -> None:
        rows = [(c.joint_id, c.position, c.velocity, c.effort, c.kp, c.kd) for c in joint_commands]
        props = [
            (c.entity_id, ffi.new("char[]", c.key.encode()), _blob(bytes(c.value)))
            for c in cbor_commands
        ]
        _check(self._lib.s2_apply(self._world, rows, len(rows), props, len(props)))

    def hold(self, joint_ids: tuple[str, ...]) -> None:
        _check(self._lib.s2_hold(self._world, list(map(entity_id, joint_ids)), len(joint_ids)))

    def step(self) -> None:
        _check(self._lib.s2_step(self._world))

    def reset(self) -> None:
        _check(self._lib.s2_reset(self._world))

    def place(self, body_id: str, pose: tuple[float, ...]) -> None:
        if len(pose) != 7:
            raise ValueError("place requires a free root and finite xyz/xyzw pose")
        _check(self._lib.s2_place(self._world, entity_id(body_id), pose))

    def close(self) -> None:
        if self._world != ffi.NULL:
            ffi.release(self._world)
            self._world = ffi.NULL


class NativeMujocoBackend(NativeBackend):
    """Reuse the USD importer once. The plugin owns its model, data and all steps."""

    def __init__(self) -> None:
        plugin = distribution("dimos-sim2-mujoco")
        super().__init__(Path(str(plugin.locate_file("dimos_sim2_mujoco/sim2_mujoco.so"))))

    def _prepare(
        self, scene: UsdModel, dt_ns: int, gravity_world: tuple[float, float, float]
    ) -> tuple[NDArray[np.uint8], bytes]:
        import mujoco

        from dimos.sim2.physics.mujoco import CompiledScene

        compiled = CompiledScene(scene, dt_ns, gravity_world, self._devices, self._rates)
        model, mounts = compiled.model, compiled.mounts
        body_ids = list(map(entity_id, compiled.body_ids))
        metadata = dict(
            bodies=compiled.body_ids,
            joints=compiled.joint_ids,
            driven=compiled.driven_joint_ids,
            roots=compiled.root_ids,
            body_ids=body_ids,
            joint_ids=[entity_id(model.joint(i).name) for i in range(model.njnt)],
            driven_ids=list(map(entity_id, compiled.driven_joint_ids)),
            initial=[
                (int(model.joint(k).qposadr[0]), float(v)) for k, v in compiled.initial.items()
            ],
            held=sorted(mounts.held) if mounts else [],
            owners=[(entity_id(k), v) for k, v in mounts.joint_owners.items()] if mounts else [],
            layout=bytes(mounts.layout.value) if mounts else b"",
            contacts=[
                dict(name=name, body=body, hz=hz, id=body_ids[body - 1])
                for name, body, hz in mounts.contact_selectors
            ]
            if mounts
            else [],
        )
        buffer = np.empty(mujoco.mj_sizeModel(model), dtype=np.uint8)
        mujoco.mj_saveModel(model, buffer=buffer)
        return buffer, cbor2.dumps(metadata)
