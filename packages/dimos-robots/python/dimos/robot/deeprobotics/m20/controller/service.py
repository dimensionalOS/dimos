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

"""The controller and the body IMU it walks on as AOS services that outlive runs (service/ in its crate), their launch lines, and a run's client."""

from __future__ import annotations

import argparse
from collections.abc import Callable
import json
import os
import subprocess
import sys
import threading
from typing import Any, get_args, get_type_hints

from pydantic import Field
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.module import Module, ModuleConfig
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.core.transport import ZenohTransport
from dimos.core.transport_factory import session_config
from dimos.hardware.sensors.imu.yesense.module import YesenseImu, YesenseImuConfig
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.std_msgs.String import String
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.controller.module import (
    M20Controller,
    M20ControllerApi,
    M20ControllerConfig,
    NavigationTerrain,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# the services' streams, outside every run's domain (the IMU's imu / imu_rpy are the controller's inputs)
SERVICE_PREFIX = "dimos/m20_controller/"
# ports the Python side serves itself (the nav goal cancel)
PYTHON_PORTS = frozenset({"goal"})
# outputs the controller sends only on change: a state_request makes it send them again
ON_CHANGE_OUTPUTS = ("dock_state", "body_height")


def ports(module: type[Module] = M20Controller) -> tuple[dict[str, type], dict[str, type]]:
    """A service's inputs and outputs: name -> message type."""
    inputs: dict[str, type] = {}
    outputs: dict[str, type] = {}
    for name, hint in get_type_hints(module).items():
        origin = getattr(hint, "__origin__", None)
        if name in PYTHON_PORTS:
            continue
        if origin is In:
            inputs[name] = get_args(hint)[0]
        elif origin is Out:
            outputs[name] = get_args(hint)[0]
    return inputs, outputs


def launch_line(config: NativeModuleConfig, module: type[NativeModule] = M20Controller) -> str:
    """The JSON line a service's native process reads on stdin (NativeModule's, with the services' topics)."""
    inputs, outputs = ports(module)
    topics = {
        name: ZenohTransport(SERVICE_PREFIX + name, message_type).channel
        for name, message_type in {**inputs, **outputs}.items()
    }
    blob = {
        "topics": topics,
        "config": config.to_config_dict(),
        "session": session_config().to_wire(),
    }
    return json.dumps(blob)


# the Yesense body IMU on AOS's UART, at its mount on the M20
M20_IMU = YesenseImuConfig(
    device=constants.IMU_DEVICE,
    read_syscall=constants.IMU_READ_SYSCALL,
    # one frame per sync as yesense_node reads: a 256 B read waits to fill (5 frames, 25 ms bursts)
    frame_sync_bytes=constants.YESENSE_FRAME_BYTES,
    frame_id=constants.IMU_FRAME,
    imu_xyz=constants.IMU_XYZ_M,
    mount_rpy_rad=constants.IMU_MOUNT_RPY_RAD,
)


class M20ControllerClientConfig(ModuleConfig):
    navigation_terrain: NavigationTerrain = "stairs"
    stand_timeout_s: float = Field(default=12.0, gt=0.0)
    rl_control_timeout_s: float = Field(default=5.0, gt=0.0)
    gait_timeout_s: float = Field(default=5.0, gt=0.0)
    navigation_mode_attempts: int = Field(default=3, ge=1)
    control_ready_timeout_s: float = Field(default=15.0, gt=0.0)
    vendor_gait_wait_s: float = Field(default=3.0, gt=0.0)
    gait_command_attempts: int = Field(default=2, ge=1)
    dock_settle_s: float = Field(default=1.0, ge=0.0)
    charge_poll_s: float = Field(default=0.25, gt=0.0)
    dock_start_timeout_s: float = Field(default=5.0, gt=0.0)
    dock_timeout_s: float = Field(default=150.0, gt=0.0)
    undock_timeout_s: float = Field(default=45.0, gt=0.0)
    report_max_age_s: float = Field(default=3.0, gt=0.0)
    busy_goal_cancel_period_s: float = Field(default=1.0, gt=0.0)
    joint_zero_timeout_s: float = Field(default=30.0, gt=0.0)


class M20ControllerClient(M20ControllerApi, Module):
    """M20Controller's ports and RPCs, served by the m20-controller service on AOS (which keeps holding the robot)."""

    config: M20ControllerClientConfig

    @rpc
    def start(self) -> None:
        inputs, outputs = ports()
        self._service: dict[str, ZenohTransport[Any]] = {
            name: ZenohTransport(SERVICE_PREFIX + name, message_type)
            for name, message_type in {**inputs, **outputs}.items()
        }
        # state requests stop at stop(): a late one (a reader joining) would otherwise reopen a closed transport
        self._request_lock = threading.Lock()
        self._stopped = False
        super().start()
        # the run's inputs go to the service, the service's outputs come into the run
        # the controller's inputs the client lacks (imu, imu_rpy) come from the m20-imu service, never a run
        for name in inputs.keys() & ports(M20ControllerClient)[0].keys():
            self._bridge(self._run_transport(name), self._service[name])

        # the service's on-change outputs again whenever a reader in the run (the dock detector) starts listening
        for name in outputs:
            self._bridge(
                self._service[name],
                self._run_transport(name),
                on_first_reader=self._request_state if name in ON_CHANGE_OUTPUTS else None,
            )
        # and now, for the client's own reading of them and any reader already listening
        self._request_state()

    @rpc
    def stop(self) -> None:
        # stop: a zero velocity; the service keeps the robot as it is
        self._send("cmd_vel", Twist.zero())
        with self._request_lock:
            self._stopped = True
        # cancel dock job first: super().stop() drops controller_report, which would make _charger() return None and send dock_cmd=cancel
        with self._status_changed:
            self._charge_job = None
            self._status_changed.notify_all()
        super().stop()
        for transport in self._service.values():
            transport.stop()

    def _run_transport(self, port: str) -> ZenohTransport[Any]:
        transport = getattr(self, port).transport
        if not isinstance(transport, ZenohTransport):
            raise TypeError(f"M20ControllerClient: {port} needs a zenoh transport (the service's)")
        return transport

    def _bridge(
        self,
        source: ZenohTransport[Any],
        target: ZenohTransport[Any],
        on_first_reader: Callable[[], None] | None = None,
    ) -> None:
        """Every sample on source's key onto target's as bytes (1 kHz joint_state: no decoding); on_first_reader when target gains a reader."""
        source.start()
        target.start()
        qos = target.topic.qos.publisher_kwargs() if target.topic.qos is not None else {}
        publisher = target.zenoh.session.declare_publisher(target.channel, **qos)
        subscriber = source.zenoh.session.declare_subscriber(
            source.channel, lambda sample: publisher.put(sample.payload)
        )
        listener = None
        if on_first_reader is not None:
            # the stubs type matching_status as a bool; it is a MatchingStatus
            def on_status(status: Any) -> None:
                if status.matching:
                    on_first_reader()

            listener = publisher.declare_matching_listener(on_status)

        def undeclare() -> None:
            if listener is not None:
                listener.undeclare()
            subscriber.undeclare()
            publisher.undeclare()

        self.register_disposable(Disposable(undeclare))

    def _can_sequence(self, what: str) -> bool:
        return True

    def _request_state(self) -> None:
        with self._request_lock:
            if not self._stopped:
                self._send("state_request", String(""))

    def _send(self, port: str, msg: Any) -> None:
        self._service[port].publish(msg)

    def _watch(self, port: str, callback: Callable[[Any], None]) -> Callable[[], None]:
        return self._service[port].subscribe(callback)


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Write the m20-controller (or m20-imu) service's launch line."
    )
    parser.add_argument(
        "--allow-gains", action="store_true", help="let commands with kp / kd reach the motors"
    )
    parser.add_argument(
        "--policy-dir",
        default="",
        help="the M20 walking policies ('' = /var/opt/robot/data/m20_policies, else ~/.cache/dimos/m20_policies)",
    )
    parser.add_argument(
        "--controller-config", default="", help="an m20_controller.toml ('' = built in)"
    )
    parser.add_argument(
        "--command-timeout-s", type=float, default=0.4, help="the vendor bridge's cmd_vel timeout"
    )
    parser.add_argument(
        "--zenoh-connect", default="tcp/127.0.0.1:7447", help="the board's zenoh router"
    )
    parser.add_argument(
        "--imu", action="store_true", help="the body IMU service's line instead of the controller's"
    )
    parser.add_argument(
        "--build", action="store_true", help="only build the service's binary, if it is missing"
    )
    return parser


def longest_router_wait() -> float:
    """The longest a session may wait for its router at start (s): the services start with AOS, often before the router."""
    field = GlobalConfig.model_fields["zenoh_connect_timeout"]
    return float(next(rule.le for rule in field.metadata if hasattr(rule, "le")))


def launch_config(argv: list[str] | None = None) -> M20ControllerConfig:
    """The controller service's config from install.sh's arguments."""
    args = _parser().parse_args(argv)
    return M20ControllerConfig(
        policy=True,
        allow_gains=args.allow_gains,
        policy_dir=args.policy_dir,
        controller_config=args.controller_config,
        command_timeout_s=args.command_timeout_s,
    )


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    global_config.update(
        zenoh_mode="client",
        zenoh_connect=args.zenoh_connect,
        zenoh_domain="",
        zenoh_connect_timeout=longest_router_wait(),
    )
    service: tuple[NativeModuleConfig, type[NativeModule]] = (
        (M20_IMU, YesenseImu) if args.imu else (launch_config(argv), M20Controller)
    )
    config, module = service
    if args.build:
        # only the build, always (nix is a cache hit when nothing changed): starting the module would open its hardware
        cwd, _ = config.resolve_paths()
        if config.build_command is not None:
            config.require_nix()
            subprocess.run(
                config.build_command,
                shell=True,
                cwd=cwd,
                env={**os.environ, **config.extra_env},
                check=True,
            )
        return 0
    sys.stdout.write(launch_line(config, module) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
