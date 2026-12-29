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

"""Record a running M20 sim2 blueprint for a video: the world's state at 30 Hz and the composed world USD. With ``--drive`` it walks the M20 itself on a plan of cmd_vel segments (published on ``cmd_vel``, as a planner would); without it, it only records (a nav goal or a person drives). ``python -m dimos.m20_sim2.video.render`` then renders the recording."""

from __future__ import annotations

import argparse
from functools import partial
import json
import math
from pathlib import Path
import pickle
from queue import Queue
import signal
import struct
import sys
import threading
import time
from typing import Any, BinaryIO

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.core.transport_factory import make_transport
from dimos.m20_sim2.scenes.modules.aic_loop import AicLoop
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.nav_msgs.Path import Path as NavPath
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.BatteryState import BatteryState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation.embodiment.m20 import M20
from dimos.porcelain.dimos import Dimos
from dimos.robot.deeprobotics.m20 import constants
from dimos.sim2.state import ORIENTATION, POSITION, body_names, body_rows
from dimos.utils.logging_config import setup_logger

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib


logger = setup_logger()

# A record's length prefix, before its JSON (a clouds record) or its encoded state.
_LENGTH_BYTES = struct.calcsize("<I")
# One point of a clouds record: x, y, z as float32.
_POINT_BYTES = 3 * np.dtype(np.float32).itemsize

# A goal's nav_status at or past PREEMPTED (SUCCEEDED, ABORTED, ...) says it is over.
SUCCEEDED_OR_OVER = GoalStatus.PREEMPTED
SUCCEEDED = GoalStatus.SUCCEEDED
PATROL_TOML = Path(__file__).parents[1] / "blueprints" / "m20_sim2_patrol.toml"

# (seconds from the start of driving, vx m/s, wz rad/s); a None ends the walk.
PLAN: list[tuple[float, float | None, float | None]] = [
    (0, 0.0, 0.0),
    (3, 0.8, 0.0),
    (13, 0.8, 0.35),
    (20, 1.2, 0.0),
    (30, 0.6, -0.4),
    (36, 0.0, 0.0),
    (39, None, None),
]


def load_recording(out: Path) -> dict[str, Any]:
    """A recording: its pickle, or, for a run stopped before writing it, the world USD and states streamed beside it as they came (``<out>.usd``, ``<out>.states``)."""
    if out.exists():
        with open(out, "rb") as f:
            recording: dict[str, Any] = pickle.load(f)
        return recording
    data = Path(f"{out}.states").read_bytes()
    states, at = [], 0
    while at + _LENGTH_BYTES <= len(data):
        (size,) = struct.unpack_from("<I", data, at)
        if at + _LENGTH_BYTES + size > len(data):
            break
        states.append(data[at + _LENGTH_BYTES : at + _LENGTH_BYTES + size])
        at += _LENGTH_BYTES + size
    meta = json.loads(Path(f"{out}.meta.json").read_text())
    return {
        "usd": Path(f"{out}.usd").read_text(),
        "states": states,
        "commands": [],
        "status": {},
        "hz": meta["hz"],
    }


def write_cloud(file: BinaryIO, kind: str, cloud: PointCloud2, wall: float) -> None:
    """One record of a ``--clouds`` file: a 4-byte length, its JSON fields, then its points as n x 3 float32."""
    points = cloud.points_f32()
    header = json.dumps(
        {"wall": wall, "kind": kind, "ts": cloud.ts, "frame": cloud.frame_id, "n": len(points)}
    ).encode()
    file.write(struct.pack("<I", len(header)) + header + points.tobytes())
    file.flush()


def load_clouds(path: Path) -> list[dict[str, Any]]:
    """The clouds a ``--clouds`` recording wrote beside its events: each a dict of its event fields and ``points`` (n x 3 float32), a torn last record dropped."""
    data = path.read_bytes()
    out, at = [], 0
    while at + _LENGTH_BYTES <= len(data):
        (size,) = struct.unpack_from("<I", data, at)
        if at + _LENGTH_BYTES + size > len(data):
            break
        record = json.loads(data[at + _LENGTH_BYTES : at + _LENGTH_BYTES + size])
        start = at + _LENGTH_BYTES + size
        end = start + _POINT_BYTES * record["n"]
        if end > len(data):
            break
        record["points"] = np.frombuffer(data[start:end], dtype=np.float32).reshape(-1, 3)
        out.append(record)
        at = end
    return out


def path_event(which: str, path: NavPath) -> dict[str, Any]:
    """A plan as the events log keeps it: its poses' positions and yaws (null where a pose has no heading, an all-zero quaternion)."""
    return {
        "which": which,
        "ts": path.ts,
        "frame": path.frame_id,
        "xyz": [list(pose.position.to_tuple()) for pose in path.poses],
        "yaw": [
            pose.orientation.euler.z if any(pose.orientation.to_tuple()) else None
            for pose in path.poses
        ],
    }


def main() -> None:
    spawn = AicLoop.mounts.robot_open
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out")
    parser.add_argument(
        "--seconds", type=float, default=0.0, help="how long to record (0: the plan's length)"
    )
    parser.add_argument("--drive", action="store_true", help="walk the M20 on --plan")
    parser.add_argument(
        "--plan",
        type=Path,
        default=None,
        help="a JSON list of [seconds from the start, vx m/s, wz rad/s] for --drive, a null vx ending the walk (default: PLAN)",
    )
    parser.add_argument(
        "--hz", type=float, default=30.0, help="world states kept a second (the video's frame rate)"
    )
    parser.add_argument(
        "--connect-timeout",
        type=float,
        default=30.0,
        help="s to wait for the running blueprint (a sim still loading its scene is slow to answer)",
    )
    parser.add_argument(
        "--goals",
        nargs="*",
        default=[],
        help="x,y,z nav goals (z the ground there) in --frame, sent one after another to the planner",
    )
    parser.add_argument(
        "--frame",
        default=spawn.frame.partition("/")[0],
        help="the frame the goals are in (the AIC loop scene's root)",
    )
    parser.add_argument(
        "--settle", type=float, default=8.0, help="seconds of mapping before the first goal"
    )
    parser.add_argument(
        "--attempts",
        type=int,
        default=tomllib.loads(PATROL_TOML.read_text())["constants"]["goal_attempts"],
        help="tries per goal (the patrol's goal_attempts)",
    )
    parser.add_argument(
        "--waypoints",
        nargs="*",
        default=[],
        help="x,y points in the world the M20 is walked through on cmd_vel, steered from its true pose (--body)",
    )
    parser.add_argument("--body", default=f"{spawn.name}/{constants.BASE_FRAME}")
    parser.add_argument("--speed", type=float, default=0.8, help="m/s along the waypoints")
    parser.add_argument(
        "--turn-gain", type=float, default=1.5, help="rad/s per rad of heading error"
    )
    parser.add_argument(
        "--max-turn",
        type=float,
        default=M20.max_yaw_rate,
        help="rad/s cap on the turn along the waypoints (the M20 planners' max_yaw_rate)",
    )
    parser.add_argument(
        "--reach", type=float, default=0.6, help="m from a waypoint that counts as reached"
    )
    parser.add_argument(
        "--request",
        default="",
        help="a request for the orchestrator (e.g. patrol), sent after --settle",
    )
    parser.add_argument(
        "--events",
        default="",
        help="also write the battery, nav status and orchestrator states, odometry, tf, goals and the global and local plans seen here (json lines)",
    )
    parser.add_argument(
        "--clouds",
        action="store_true",
        help="with --events, also write each local_map and ground_support cloud to <events>.clouds (load_clouds reads them; a few MB a second)",
    )
    args = parser.parse_args()
    plan = [tuple(step) for step in json.loads(args.plan.read_text())] if args.plan else PLAN
    seconds = args.seconds or plan[-1][0]
    app = Dimos.connect(timeout=args.connect_timeout)
    sim: Any = app.SimModule
    world_usd = sim.get_world_usd()
    # streamed as they come, so a run stopped hard keeps what it recorded (load_recording reads them back)
    Path(f"{args.out}.usd").write_text(world_usd)
    Path(f"{args.out}.meta.json").write_text(json.dumps({"hz": args.hz}))
    streamed = open(f"{args.out}.states", "wb")
    lock = threading.Lock()
    states: list[bytes] = []
    commands: list[tuple[int, float, float]] = []
    step_ns = round(1e9 / args.hz)
    next_ns = [0]
    done = threading.Event()
    settled = threading.Event()
    cmd_vel = make_transport("cmd_vel", Twist)
    waypoints = [tuple(float(v) for v in point.split(",")) for point in args.waypoints]
    start = time.time()

    def on_cmd_vel(twist: Twist) -> None:
        if not done.is_set():
            commands.append((time.time_ns(), twist.linear.x, twist.angular.z))

    def drive(vx: float, wz: float) -> None:
        twist = Twist(linear=Vector3(vx, 0, 0), angular=Vector3(0, 0, wz))
        cmd_vel.publish(twist)
        on_cmd_vel(twist)

    def steer(x: float, y: float, yaw: float) -> None:
        """Walk on toward the next waypoint from the body's true pose."""
        while waypoints and math.hypot(waypoints[0][0] - x, waypoints[0][1] - y) < args.reach:
            logger.info("waypoint reached", waypoint=waypoints.pop(0))
        if not waypoints:
            drive(0.0, 0.0)
            logger.info("waypoints done")
            done.set()
            return
        error = math.atan2(waypoints[0][1] - y, waypoints[0][0] - x) - yaw
        error = math.atan2(math.sin(error), math.cos(error))
        # slow down while facing away, so it turns on the spot rather than swinging wide
        turn = max(-args.max_turn, min(args.max_turn, args.turn_gain * error))
        drive(args.speed * max(0.0, math.cos(error)), turn)

    def on_state(msg: WorldState) -> None:
        """Keep a state each video frame, and drive the M20 then."""
        t = msg.header.time_ns
        with lock:
            if done.is_set() or t < next_ns[0]:
                return
            next_ns[0] = t + step_ns
            encoded = msg.lcm_encode()
            states.append(encoded)
            streamed.write(struct.pack("<I", len(encoded)) + encoded)
            streamed.flush()
        if waypoints and settled.is_set() and args.body in body_names(msg):
            row = body_rows(msg)[body_names(msg).index(args.body)]
            yaw = Rotation.from_quat(row[ORIENTATION]).as_euler("xyz")[2]
            steer(float(row[POSITION][0]), float(row[POSITION][1]), float(yaw))
        if args.drive:
            _, vx, wz = [p for p in plan if p[0] <= time.time() - start][-1]
            if vx is None:
                done.set()
            else:
                drive(vx, wz or 0.0)

    events = open(args.events, "w") if args.events else None

    def event(kind: str, data: Any) -> None:
        if events is not None and not done.is_set():
            events.write(json.dumps({"wall": time.time(), "kind": kind, **data}) + "\n")
            events.flush()

    last_state: list[str] = [""]

    def on_orchestrator(message: String) -> None:
        state = json.loads(message.data)
        summary = json.dumps(
            {"active": state.get("active"), "blackboard": state.get("blackboard")}, sort_keys=True
        )
        if summary != last_state[0]:
            last_state[0] = summary
            event(
                "orchestrator",
                {"active": state.get("active"), "blackboard": state.get("blackboard")},
            )

    if events is not None:
        battery = make_transport("battery", BatteryState)
        battery.subscribe(
            lambda b: event(
                "battery", {"ts": b.ts, "percentage": b.percentage, "status": b.power_supply_status}
            )
        )
        nav = make_transport("nav_status", GoalStatus)
        nav.subscribe(
            lambda g: event(
                "nav_status",
                {
                    "status": g.status,
                    "goal_stamp": g.goal_id.stamp.sec + g.goal_id.stamp.nsec / 1e9,
                },
            )
        )
        orchestrator = make_transport("orchestrator_state", String)
        orchestrator.subscribe(on_orchestrator)
        odometry = make_transport("slam_odom", Odometry)
        odometry.subscribe(
            lambda o: event(
                "odom",
                {
                    "ts": o.ts,
                    "frame": o.frame_id,
                    "child": o.child_frame_id,
                    "xyz": list(o.pose.position.to_tuple()),
                    "quat": list(o.pose.orientation.to_tuple()),
                },
            )
        )
        tf = make_transport("tf", TFMessage)

        def on_tf(message: TFMessage) -> None:
            for t in message.transforms:
                # world -> map (odometry) and world -> the premap's frame (relocalization's fixes)
                if t.frame_id == constants.WORLD_FRAME:
                    event(
                        "tf",
                        {
                            "ts": t.ts,
                            "parent": t.frame_id,
                            "child": t.child_frame_id,
                            "xyz": list(t.translation.to_tuple()),
                            "quat": list(t.rotation.to_tuple()),
                        },
                    )

        tf.subscribe(on_tf)
        goal = make_transport("goal", PoseStamped)
        goal.subscribe(
            lambda g: event("goal", {"frame": g.frame_id, "xyz": list(g.position.to_tuple())})
        )

        # the global plan (MLS's) and the local planner's, as the follower gets them
        def on_path(which: str, p: NavPath) -> None:
            event("path", path_event(which, p))

        for topic, which in (("planner_path", "global"), ("path", "local")):
            make_transport(topic, NavPath).subscribe(partial(on_path, which))
    clouds = open(f"{args.events}.clouds", "wb") if args.events and args.clouds else None
    clouds_lock = threading.Lock()

    def on_cloud(kind: str, cloud: PointCloud2) -> None:
        with clouds_lock:
            if clouds is not None and not done.is_set():
                write_cloud(clouds, kind, cloud, time.time())

    if clouds is not None:
        for kind in ("local_map", "ground_support"):
            make_transport(kind, PointCloud2).subscribe(partial(on_cloud, kind))
    observations = make_transport("observations", WorldState)
    unsubscribe = observations.subscribe(on_state)
    goals = [tuple(float(v) for v in goal.split(",")) for goal in args.goals]
    # each goal's end (its nav_status at or past PREEMPTED), None once the recording is done
    over: Queue[int | None] = Queue()
    if not args.drive and not waypoints:
        cmd_vel.subscribe(on_cmd_vel)

        def on_nav_status(message: GoalStatus) -> None:
            if message.status >= SUCCEEDED_OR_OVER:
                over.put(message.status)

        make_transport("nav_status", GoalStatus).subscribe(on_nav_status)

    def run_goals() -> None:
        """Send each goal to the planner once mapping settles, again on a failure up to --attempts tries."""
        planner: Any = app.get_module("MLSPlannerNative")
        settled.wait()
        result: int | None = None
        for index, (x, y, z) in enumerate(goals):
            for attempt in range(1, args.attempts + 1):
                while not over.empty():
                    over.get_nowait()
                if done.is_set():
                    return
                planner.go_to(PoseStamped(frame_id=args.frame, position=Vector3(x, y, z)))
                logger.info("goal", index=index, goal=(x, y, z), attempt=attempt)
                result = over.get()
                if result is None:
                    return
                if result == SUCCEEDED:
                    break
        logger.info("goals done", last_status=result)
        done.set()

    requests = make_transport("orchestrator_request", String) if args.request else None

    def settle() -> None:
        if requests is not None:
            requests.publish(String(args.request))
            event("request", {"request": args.request})
            logger.info("requested", request=args.request)
        settled.set()

    settling = threading.Timer(args.settle, settle)
    settling.start()
    goal_runner = threading.Thread(target=run_goals, daemon=True) if goals else None
    if goal_runner is not None:
        goal_runner.start()
    # a clean stop (Ctrl-C, SIGTERM) ends the recording early and still writes it
    for stop in (signal.SIGINT, signal.SIGTERM):
        signal.signal(stop, lambda *_: done.set())
    done.wait(seconds)
    done.set()
    settling.cancel()
    over.put(None)
    if events is not None:
        events.close()
    if clouds is not None:
        with clouds_lock:
            clouds.close()
    unsubscribe()
    observations.stop()
    status = sim.status()
    with lock:
        streamed.close()
    with open(args.out, "wb") as f:
        pickle.dump(
            {
                "usd": world_usd,
                "states": states,
                "commands": commands,
                "status": status,
                "hz": args.hz,
            },
            f,
        )
    logger.info("recorded", states=len(states), sim=status)
    app.stop()


if __name__ == "__main__":
    main()
