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

import hashlib
from pathlib import Path

import pytest

from dimos.control.policy_record import PolicyCommandRecord
from dimos.evals.environments.lib.g1_effort import Array, EffortCheck, check_effort
from dimos.imitation.dataprep.schema import Episode
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES


def _feedforward(
    q: Array, dq: Array, kp: Array, kd: Array, ff: Array, pos: Array, vel: Array
) -> Array:
    return ff


def _check(tmp_path: Path, defect: str = "", validation_start: float = 0.15) -> EffortCheck:
    size = len(G1_JOINT_NAMES)
    zeros = [0.0] * size
    with SqliteStore(path=tmp_path / "test.db") as store:
        commands = store.stream("motor_command", MotorCommandArray, codec="lcm")
        metadata = store.stream("policy_command_record", PolicyCommandRecord, codec="pickle")
        states = store.stream("joint_state", JointState, codec="lcm")
        for i in range(16):
            ts = 1 + i * 0.02
            # Keep validation targets distinct. In one test an extra
            # validation-only delay makes refitting on this interval tempting.
            force = 0 if defect == "flat" else i
            cmd = MotorCommandArray(timestamp=ts, q=zeros, tau=[force] * size)
            commands.append(cmd, ts=ts)
            if i == 3 and defect == "missing":
                continue
            digest = hashlib.sha256(cmd.lcm_encode()).hexdigest()
            meta = PolicyCommandRecord(
                ts=ts,
                session="sim",
                sequence=i + 1,
                epoch=int(defect == "epoch" and i > 6),
                robot="g1",
                task="test_controller",
                policy_type="test",
                command_port="motor_command",
                command_type=f"{MotorCommandArray.__module__}.{MotorCommandArray.__qualname__}",
                command_sha256="b" * 64 if i == 3 and defect == "changed" else digest,
            )
            metadata.append(meta, ts=ts)
        for i in range(300):
            ts = 1 + (i + 0.5) / 1000
            latency = 12 if defect == "later" and i >= 150 else 8
            observed = max(0, (i - latency) // 20)
            names = list(G1_JOINT_NAMES)
            if i == 19 and defect == "order":
                names.reverse()
            if i == 19 and defect == "gap":
                continue
            state = JointState(
                ts=ts, name=names, position=zeros, velocity=zeros, effort=[observed] * size
            )
            states.append(state, ts=ts + 3e-9 if defect == "stamp" and i == 19 else ts)
        return check_effort(
            store,
            Episode(id="sim", start_ts=1, end_ts=1.31),
            _feedforward,
            fit=(0, 0.12),
            validation=(validation_start, 0.30),
            delays_s=[i * 0.001 for i in range(16)],
            max_command_gap_s=0.03,
            max_state_gap_s=0.0015,
        )


def test_known_delay_evaluates_only_a_frozen_alignment(tmp_path: Path) -> None:
    result = _check(tmp_path)
    assert result.effective_delay_s == pytest.approx(0.008)
    assert result.validation_baseline_rmse_nm > 0 and result.validation_rmse_nm == 0
    assert result.fit_rows == 105 and result.validation_rows == 150
    assert result.recorded_commands == result.policy_records == result.exact_matches == 16
    assert result.discontinuities_s == ()


def test_joint_clock_rejects_even_small_offsets_beyond_wire_encoding(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="joint clock"):
        _check(tmp_path, "stamp")


def test_later_clock_change_cannot_refit_on_validation(tmp_path: Path) -> None:
    result = _check(tmp_path, "later")
    assert result.effective_delay_s == pytest.approx(0.008)
    assert result.validation_rmse_nm > 0


@pytest.mark.parametrize("defect", ["missing", "changed"])
def test_gap_cannot_be_filled_with_adjacent_commands(tmp_path: Path, defect: str) -> None:
    result = _check(tmp_path, defect)
    assert result.missing_sequences == int(defect == "missing")
    assert result.discontinuities_s == pytest.approx((0.06, 0.08))
    assert result.exact_matches == 15
    assert result.fit_rows == 50
    assert result.validation_rows == 150


def test_missing_feedback_is_excluded(tmp_path: Path) -> None:
    check = _check(tmp_path, "gap")
    assert check.fit_excluded == 16
    assert check.fit_rows == 103


@pytest.mark.parametrize(
    "defect,reason",
    [("epoch", "one policy"), ("flat", "does not distinguish"), ("order", "joint clock or order")],
)
def test_bad_provenance_excitation_and_order_are_rejected(
    tmp_path: Path, defect: str, reason: str
) -> None:
    with pytest.raises(ValueError, match=reason):
        _check(tmp_path, defect)


def test_windows_cannot_share_command_history(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="disjoint"):
        _check(tmp_path, validation_start=0.13)


def test_missing_streams_do_not_create_empty_channels(tmp_path: Path) -> None:
    with SqliteStore(path=tmp_path / "empty.db") as store:
        with pytest.raises(ValueError, match="Missing G1 recording streams"):
            check_effort(
                store,
                Episode(id="sim", start_ts=1, end_ts=2),
                _feedforward,
                fit=(0, 0.2),
                validation=(0.4, 0.8),
                delays_s=(0, 0.001),
                max_command_gap_s=0.03,
                max_state_gap_s=0.01,
            )
        assert not store.list_streams()
