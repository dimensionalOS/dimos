# Copyright 2025-2026 Dimensional Inc.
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

"""Shared-memory buffers for sim-manipulator IPC.

Layout for exchanging joint state and commands between ``MujocoSimModule``
(which owns the physics engine) and ``MujocoArmConnection`` (the arm's
connection module). Modeled after ``dimos.simulation.mujoco.shared_memory``
(the Go2 SHM pattern).

Names are deterministic: both sides derive them from the resolved MJCF path,
so no name exchange over RPC is needed. The sim module creates the buffers
and signals ``ready``; the connection attaches to them by name.
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
from multiprocessing import resource_tracker
from multiprocessing.shared_memory import SharedMemory
from pathlib import Path
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.utils.logging_config import setup_logger
from dimos.utils.shm import attach_shm

logger = setup_logger()

# Upper bound on joint count per sim.  Manipulators use <=10; humanoids
# (29 joints) push higher.  32 leaves headroom while keeping all
# per-joint buffers tiny (32 floats = 256 B).
MAX_JOINTS = 32
_FLOAT_BYTES = 8  # float64
_INT32_BYTES = 4

_joint_array_size = MAX_JOINTS * _FLOAT_BYTES  # float64 array

# Gripper segment slots: position, target, range_lo, range_hi.
_GRP_SLOTS = 4

# Element counts for control and sequence arrays.
_NUM_CTRL_FIELDS = 5  # [ready, stop, command_mode, num_joints, arm_joints]

# Buffer sizes (in bytes).
# Keys are short to stay under macOS PSHMNAMLEN (31 bytes).
_shm_sizes = {
    # Manipulator-shared layout
    "pos": _joint_array_size,
    "vel": _joint_array_size,
    "eff": _joint_array_size,
    "pos_t": _joint_array_size,
    "vel_t": _joint_array_size,
    # [gripper_qpos, gripper_target, range_lo, range_hi]. gripper_qpos is the
    # raw MJCF joint value; gripper_target is in the command coordinate, which
    # runs the other way (see ManipShmReader.read_gripper_position).
    "grp": _GRP_SLOTS * _FLOAT_BYTES,
    # Bookkeeping
    "ctl": _NUM_CTRL_FIELDS * _INT32_BYTES,  # [ready, stop, command_mode, num_joints]
}

# Sequence counter indices.
SEQ_POSITIONS = 0
SEQ_VELOCITIES = 1
SEQ_EFFORTS = 2
SEQ_POSITION_CMD = 3
SEQ_VELOCITY_CMD = 4
SEQ_GRIPPER_STATE = 5
SEQ_GRIPPER_CMD = 6
# Not a counter: CLOCK_MONOTONIC ns of the writer's last joint-state write.
# The clock is shared by every process on the host, so readers compare it
# directly against their own time.monotonic_ns().
SEQ_STATE_TIME_NS = SEQ_GRIPPER_CMD + 1
_NUM_SEQ_COUNTERS = SEQ_STATE_TIME_NS + 1
_shm_sizes["seq"] = _NUM_SEQ_COUNTERS * _FLOAT_BYTES  # int64 counters

# Control indices.
CTRL_READY = 0
CTRL_STOP = 1
CTRL_COMMAND_MODE = 2
CTRL_NUM_JOINTS = 3
CTRL_ARM_JOINTS = 4

# Joint state that stops advancing for this long belongs to a dead or orphaned simulator.
STATE_STALE_TIMEOUT_S = 5.0

# Command modes.
CMD_MODE_POSITION = 0
CMD_MODE_VELOCITY = 1

_NAME_PREFIX = "dmjm"


def shm_key_from_path(config_path: Path | str) -> str:
    """Derive a deterministic short key from an MJCF path.

    Both sim module and connection compute the same key from the same path,
    so SHM buffer names can be agreed upon without an RPC round-trip.
    """
    resolved = str(Path(config_path).expanduser().resolve())
    return hashlib.md5(resolved.encode("utf-8")).hexdigest()[:12]


_ATTACH_WINDOW_S = 0.5


def _buffer_name(key: str, buffer: str) -> str:
    return f"{_NAME_PREFIX}_{key}_{buffer}"


def _unregister(shm: SharedMemory) -> SharedMemory:
    """Detach ``shm`` from ``resource_tracker`` to silence spurious warnings.

    Same technique as ``dimos.simulation.mujoco.shared_memory._unregister``.
    """
    try:
        resource_tracker.unregister(shm._name, "shared_memory")  # type: ignore[attr-defined]
    except Exception:
        pass
    return shm


@dataclass(frozen=True)
class ManipShmSet:
    """Frozen set of named SharedMemory buffers for sim <-> connection IPC."""

    pos: SharedMemory
    vel: SharedMemory
    eff: SharedMemory
    pos_t: SharedMemory
    vel_t: SharedMemory
    grp: SharedMemory
    # Bookkeeping
    seq: SharedMemory
    ctl: SharedMemory

    @classmethod
    def create(cls, key: str) -> ManipShmSet:
        """Create new SHM buffers with deterministic names derived from *key*"""
        buffers: dict[str, SharedMemory] = {}
        for buffer_name, size in _shm_sizes.items():
            name = _buffer_name(key, buffer_name)
            try:
                stale = _unregister(SharedMemory(name=name))
                stale.close()
                try:
                    stale.unlink()
                    logger.info("ManipShmSet: unlinked stale SHM", name=name)
                except FileNotFoundError:
                    pass
            except FileNotFoundError:
                pass
            buffers[buffer_name] = SharedMemory(create=True, size=size, name=name)
        return cls(**buffers)

    @classmethod
    def attach(cls, key: str) -> ManipShmSet:
        """Attach to existing SHM buffers created by the sim side.

        seq and ctl go first because create() replaces them last: a fresh seq
        means every buffer attached after it is fresh too.
        """
        buffers: dict[str, SharedMemory] = {}
        for buffer_name in ("seq", "ctl", *(n for n in _shm_sizes if n not in ("seq", "ctl"))):
            name = _buffer_name(key, buffer_name)
            buffers[buffer_name] = attach_shm(name, timeout=_ATTACH_WINDOW_S)
        return cls(**buffers)

    def as_list(self) -> list[SharedMemory]:
        return [getattr(self, k) for k in _shm_sizes]


class ManipShmWriter:
    """Sim-side handle: writes joint state, reads command targets.
    Owned by ``MujocoSimModule``. Creates the SHM buffers on init and
    unlinks them on cleanup.
    """

    shm: ManipShmSet

    def __init__(self, key: str) -> None:
        self.shm = ManipShmSet.create(key)
        self._last_pos_cmd_seq = 0
        self._last_vel_cmd_seq = 0
        self._last_gripper_cmd_seq = 0
        # Zero everything.
        for buf in self.shm.as_list():
            np.ndarray((buf.size,), dtype=np.uint8, buffer=buf.buf)[:] = 0

    def write_joint_state(
        self,
        positions: list[float],
        velocities: list[float],
        efforts: list[float],
    ) -> None:
        n = min(len(positions), MAX_JOINTS)
        pos_arr = self._array(self.shm.pos, MAX_JOINTS, np.float64)
        vel_arr = self._array(self.shm.vel, MAX_JOINTS, np.float64)
        eff_arr = self._array(self.shm.eff, MAX_JOINTS, np.float64)
        pos_arr[:n] = positions[:n]
        vel_arr[:n] = velocities[:n]
        eff_arr[:n] = efforts[:n]
        self._mark_joint_state()
        self._increment_seq(SEQ_VELOCITIES)
        self._increment_seq(SEQ_EFFORTS)

    def write_gripper_state(self, position: float) -> None:
        """Publish the gripper's raw MJCF joint value."""
        arr = self._array(self.shm.grp, _GRP_SLOTS, np.float64)
        arr[0] = position
        self._increment_seq(SEQ_GRIPPER_STATE)

    def write_gripper_range(self, low: float, high: float) -> None:
        """Publish the gripper joint's MJCF range; written once at startup."""
        arr = self._array(self.shm.grp, _GRP_SLOTS, np.float64)
        arr[2] = low
        arr[3] = high

    def read_position_command(self, num_joints: int) -> NDArray[np.float64] | None:
        """Return a copy of position targets if a new command arrived since last call."""
        seq = self._get_seq(SEQ_POSITION_CMD)
        if seq <= self._last_pos_cmd_seq:
            return None
        self._last_pos_cmd_seq = seq
        arr = self._array(self.shm.pos_t, MAX_JOINTS, np.float64)
        result: NDArray[np.float64] = arr[:num_joints].copy()
        return result

    def read_velocity_command(self, num_joints: int) -> NDArray[np.float64] | None:
        seq = self._get_seq(SEQ_VELOCITY_CMD)
        if seq <= self._last_vel_cmd_seq:
            return None
        self._last_vel_cmd_seq = seq
        arr = self._array(self.shm.vel_t, MAX_JOINTS, np.float64)
        result: NDArray[np.float64] = arr[:num_joints].copy()
        return result

    def read_gripper_command(self) -> float | None:
        seq = self._get_seq(SEQ_GRIPPER_CMD)
        if seq <= self._last_gripper_cmd_seq:
            return None
        self._last_gripper_cmd_seq = seq
        arr = self._array(self.shm.grp, _GRP_SLOTS, np.float64)
        return float(arr[1])

    def read_command_mode(self) -> int:
        return int(self._control()[CTRL_COMMAND_MODE])

    def signal_ready(self, num_joints: int, arm_joints: int | None = None) -> None:
        ctrl = self._control()
        ctrl[CTRL_NUM_JOINTS] = num_joints
        ctrl[CTRL_ARM_JOINTS] = num_joints if arm_joints is None else arm_joints
        ctrl[CTRL_READY] = 1

    def signal_stop(self) -> None:
        self._control()[CTRL_STOP] = 1

    def should_stop(self) -> bool:
        return bool(self._control()[CTRL_STOP] == 1)

    def cleanup(self) -> None:
        for shm in self.shm.as_list():
            try:
                shm.close()
            except FileNotFoundError:
                pass  # already detached
            except OSError as exc:
                logger.warning("SHM close failed", name=shm.name, error=str(exc))
            try:
                shm.unlink()
            except FileNotFoundError:
                pass  # already unlinked (e.g. cleanup called twice)
            except OSError as exc:
                logger.warning("SHM unlink failed", name=shm.name, error=str(exc))

    def _array(self, buf: SharedMemory, n: int, dtype: Any) -> NDArray[Any]:
        return np.ndarray((n,), dtype=dtype, buffer=buf.buf)

    def _control(self) -> NDArray[np.int32]:
        return np.ndarray((_NUM_CTRL_FIELDS,), dtype=np.int32, buffer=self.shm.ctl.buf)

    def _mark_joint_state(self) -> None:
        self._increment_seq(SEQ_POSITIONS)
        seq_arr = np.ndarray((_NUM_SEQ_COUNTERS,), dtype=np.int64, buffer=self.shm.seq.buf)
        seq_arr[SEQ_STATE_TIME_NS] = time.monotonic_ns()

    def _increment_seq(self, index: int) -> None:
        seq_arr = np.ndarray((_NUM_SEQ_COUNTERS,), dtype=np.int64, buffer=self.shm.seq.buf)
        seq_arr[index] += 1

    def _get_seq(self, index: int) -> int:
        seq_arr = np.ndarray((_NUM_SEQ_COUNTERS,), dtype=np.int64, buffer=self.shm.seq.buf)
        return int(seq_arr[index])


class ManipShmReader:
    """Connection-side handle: reads joint state, writes command targets.

    Owned by ``MujocoArmConnection``. Attaches to existing buffers created by
    the sim module; does not unlink them on cleanup.
    """

    shm: ManipShmSet

    def __init__(self, key: str) -> None:
        self.shm = ManipShmSet.attach(key)

    @classmethod
    def wait_for_live(
        cls,
        key: str,
        *,
        attach_timeout_s: float,
        ready_timeout_s: float,
        poll_s: float,
        probe_timeout_s: float = 0.2,
    ) -> ManipShmReader | None:
        attach_deadline = time.monotonic() + attach_timeout_s
        ready_deadline: float | None = None
        while True:
            deadline = ready_deadline or attach_deadline
            if time.monotonic() > deadline:
                return None
            try:
                candidate = cls(key)
            except FileNotFoundError:
                time.sleep(poll_s)
                continue
            if ready_deadline is None:
                ready_deadline = time.monotonic() + ready_timeout_s
            initial_seq = candidate.position_sequence()
            probe_deadline = min(ready_deadline, time.monotonic() + probe_timeout_s)
            while time.monotonic() <= probe_deadline:
                current_seq = candidate.position_sequence()
                if candidate.is_ready() and current_seq != initial_seq:
                    return candidate
                if candidate.should_stop():
                    break
                time.sleep(poll_s)
            candidate.cleanup()

    def read_positions(self, num_joints: int) -> list[float]:
        arr = np.ndarray((MAX_JOINTS,), dtype=np.float64, buffer=self.shm.pos.buf)
        return [float(x) for x in arr[:num_joints]]

    def read_velocities(self, num_joints: int) -> list[float]:
        arr = np.ndarray((MAX_JOINTS,), dtype=np.float64, buffer=self.shm.vel.buf)
        return [float(x) for x in arr[:num_joints]]

    def read_efforts(self, num_joints: int) -> list[float]:
        arr = np.ndarray((MAX_JOINTS,), dtype=np.float64, buffer=self.shm.eff.buf)
        return [float(x) for x in arr[:num_joints]]

    def read_gripper_position(self) -> float:
        """Measured gripper position in the coordinate commands are given in.

        The sim publishes the raw MJCF joint value, which runs opposite to the
        command coordinate (``MujocoSimModule._gripper_joint_to_ctrl`` inverts),
        so reflect it about the joint range. Without that reflection a closed
        gripper reads as the open end of its range.
        """
        arr = np.ndarray((_GRP_SLOTS,), dtype=np.float64, buffer=self.shm.grp.buf)
        low, high = float(arr[2]), float(arr[3])
        if high <= low:
            return float(arr[0])
        return low + high - float(arr[0])

    def read_gripper_range(self) -> tuple[float, float]:
        """Read the published MJCF gripper range; (0.0, 1.0) if undeclared."""
        arr = np.ndarray((_GRP_SLOTS,), dtype=np.float64, buffer=self.shm.grp.buf)
        low, high = float(arr[2]), float(arr[3])
        return (low, high) if high > low else (0.0, 1.0)

    def write_position_command(self, positions: list[float]) -> None:
        n = min(len(positions), MAX_JOINTS)
        arr = np.ndarray((MAX_JOINTS,), dtype=np.float64, buffer=self.shm.pos_t.buf)
        arr[:n] = positions[:n]
        self._set_command_mode(CMD_MODE_POSITION)
        self._increment_seq(SEQ_POSITION_CMD)

    def write_velocity_command(self, velocities: list[float]) -> None:
        n = min(len(velocities), MAX_JOINTS)
        arr = np.ndarray((MAX_JOINTS,), dtype=np.float64, buffer=self.shm.vel_t.buf)
        arr[:n] = velocities[:n]
        self._set_command_mode(CMD_MODE_VELOCITY)
        self._increment_seq(SEQ_VELOCITY_CMD)

    def write_gripper_command(self, position: float) -> None:
        arr = np.ndarray((_GRP_SLOTS,), dtype=np.float64, buffer=self.shm.grp.buf)
        arr[1] = position
        self._increment_seq(SEQ_GRIPPER_CMD)

    def is_ready(self) -> bool:
        return bool(self._control()[CTRL_READY] == 1)

    def position_sequence(self) -> int:
        return self._get_seq(SEQ_POSITIONS)

    def is_live(self, stale_after_s: float | None = None) -> bool:
        if self.should_stop():
            return False
        written_ns = self._get_seq(SEQ_STATE_TIME_NS)
        if written_ns == 0:
            return False
        limit = STATE_STALE_TIMEOUT_S if stale_after_s is None else stale_after_s
        return time.monotonic_ns() - written_ns <= limit * 1e9

    def should_stop(self) -> bool:
        return bool(self._control()[CTRL_STOP] == 1)

    def num_joints(self) -> int:
        return int(self._control()[CTRL_NUM_JOINTS])

    def arm_joints(self) -> int:
        return int(self._control()[CTRL_ARM_JOINTS])

    def signal_stop(self) -> None:
        self._control()[CTRL_STOP] = 1

    def cleanup(self) -> None:
        for shm in self.shm.as_list():
            try:
                shm.close()
            except FileNotFoundError:
                pass  # already detached
            except OSError as exc:
                logger.warning("SHM close failed", name=shm.name, error=str(exc))

    def _control(self) -> NDArray[np.int32]:
        return np.ndarray((_NUM_CTRL_FIELDS,), dtype=np.int32, buffer=self.shm.ctl.buf)

    def _set_command_mode(self, mode: int) -> None:
        self._control()[CTRL_COMMAND_MODE] = mode

    def _increment_seq(self, index: int) -> None:
        seq_arr = np.ndarray((_NUM_SEQ_COUNTERS,), dtype=np.int64, buffer=self.shm.seq.buf)
        seq_arr[index] += 1

    def _get_seq(self, index: int) -> int:
        seq_arr = np.ndarray((_NUM_SEQ_COUNTERS,), dtype=np.int64, buffer=self.shm.seq.buf)
        return int(seq_arr[index])
