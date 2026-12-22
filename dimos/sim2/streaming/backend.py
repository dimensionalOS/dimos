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

"""Bounded moving collision regions for a regular Sim2 MuJoCo plant."""

from collections import OrderedDict, deque
from collections.abc import Iterable, Mapping
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
import math
import time

import mujoco as mj
import numpy as np

from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.streaming.geometry import (
    PREFIX,
    XY,
    Centers,
    CollisionSource,
    Compiler,
    Vertices,
    Window,
)
from dimos.sim2.streaming.transfer import transfer


@dataclass(frozen=True)
class StreamConfig:
    """Lengths in metres, local XY path, source origin in global XYZ."""

    origin: tuple[float, float, float] = (0.0, 0.0, 0.0)
    half_extent: float = 12.0
    stride: float = 6.0
    guard: float = 2.0
    braking: float = 2.0
    thickness: float = 0.05
    cache_size: int = 2
    max_regions: int = 8
    max_pieces: int = 8192
    timeout_s: float = 30.0

    def __post_init__(self) -> None:
        if not (
            len(self.origin) == 3
            and np.isfinite(
                (
                    *self.origin,
                    self.half_extent,
                    self.stride,
                    self.guard,
                    self.braking,
                    self.thickness,
                    self.timeout_s,
                )
            ).all()
            and self.guard > 0
            and 0 < self.stride < self.half_extent - self.guard
            and self.thickness > 0
            and self.braking > 0
            and self.timeout_s > 0
            and self.cache_size >= 0
            and self.max_regions >= 1
            and self.max_pieces >= 1
        ):
            raise ValueError("Invalid streaming bounds, cache or timing")


@dataclass(frozen=True)
class Swap:
    time_s: float
    centers: Centers
    pieces: int
    contacts: int
    build_s: float
    blocked_s: float
    cached: bool
    acceleration_change: float


class StreamingMujocoBackend(MujocoBackend):
    """Stream static geometry around free bodies. Keep the entire articulated plant resident.

    Supply a fresh backend per SimModule. Geometry must be immutable for the
    lifetime of a scene. The guard must exceed the robot's reach plus travel
    during one step. Background builds cannot advance the simulation clock.
    """

    def __init__(
        self,
        source: CollisionSource,
        config: StreamConfig = StreamConfig(),
        *,
        route: tuple[XY, ...] = (),
        focus: str | None = None,
        scene: UsdModel | None = None,
        simulated: Iterable[SimulatedRobot] = (),
        object_contact_rates: Mapping[str, float] | None = None,
    ) -> None:
        self.config = config
        self.source = source
        self.focus = focus
        self.set_route(route)
        self.window: Window | None = None
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="sim2-collision")
        self._pending: Future[Window] | None = None
        self._cache: OrderedDict[Centers, Window] = OrderedDict()
        self._latencies: deque[float] = deque([0.1], maxlen=12)
        self.history: deque[Swap] = deque(maxlen=256)
        self.swaps = self.waits = self.rejected = self.hits = 0
        self.min_margin = math.inf
        self._closed = False
        try:
            super().__init__(scene, simulated, object_contact_rates=object_contact_rates)
        except BaseException:
            self.close()
            raise

    def set_route(self, points: tuple[XY, ...]) -> None:
        """Optional hint for the first free root. It never writes motion commands."""
        route = np.asarray(points, dtype=np.float64)
        if len(points) and (
            len(points) < 2 or route.shape != (len(points), 2) or not np.isfinite(route).all()
        ):
            raise ValueError("Route needs two or more finite XY waypoints")
        self._route = route.copy()

    def _compile_model(self, spec: mj.MjSpec) -> mj.MjModel:
        if self._closed or self.window is not None:
            raise RuntimeError("Use a new streaming backend for each scene")
        if any(g.name.startswith(PREFIX) for g in spec.geoms):
            raise ValueError(f"{PREFIX} is reserved for streamed geometry")
        cfg = self.config
        self._compiler = Compiler(
            spec, self.source, cfg.origin, cfg.half_extent, cfg.max_pieces, cfg.thickness
        )
        return super()._compile_model(spec)

    def _roots(self) -> None:
        roots = list(np.flatnonzero(self.model.jnt_type == mj.mjtJoint.mjJNT_FREE))
        if not roots:
            raise ValueError("Streaming requires a free root")
        if self.focus is not None:
            if self.focus not in self.root_ids:
                raise ValueError(f"No free root named {self.focus}")
            roots.insert(0, roots.pop(self.root_ids.index(self.focus)))
        self._root_q = self.model.jnt_qposadr[roots, None] + np.arange(2)
        self._root_v = self.model.jnt_dofadr[roots, None] + np.arange(2)

    def _ahead(self, pos: Vertices, vel: Vertices) -> Vertices:
        cfg = self.config
        speed = math.hypot(*vel)
        if speed < 0.02:
            return pos
        travel = min(
            (cfg.half_extent - cfg.guard - cfg.stride * 0.5) * 0.8,
            speed * (max(self._latencies) + 0.1) + speed**2 / (2 * cfg.braking),
        )
        predicted = pos + vel * (travel / speed)
        if not len(self._route):
            return predicted
        # Project onto the nearest segment then consume the look-ahead
        # distance along upcoming bends. Ignore stale or opposing hints.
        a = self._route[:-1]
        delta = self._route[1:] - a
        length = np.maximum(np.linalg.norm(delta, axis=1), 1e-9)
        frac = np.clip(((pos - a) * delta).sum(axis=1) / length**2, 0.0, 1.0)
        nearest = a + frac[:, None] * delta
        i = int(np.argmin(np.sum((pos - nearest) ** 2, axis=1)))
        if np.linalg.norm(nearest[i] - pos) > cfg.stride or vel @ delta[i] <= 0:
            return predicted
        start: Vertices = nearest[i]
        for end in self._route[i + 1 :]:
            step = float(np.linalg.norm(end - start))
            if step >= travel:
                return np.asarray(start + (end - start) * (travel / step), dtype=np.float64)
            travel -= step
            start = end
        return start

    def _targets(self, xy: Vertices, *, predict: bool) -> Centers:
        cfg = self.config
        centers: list[XY] = []
        velocity = self.data.qvel[self._root_v]
        for i, p in enumerate(xy):
            target = p
            if predict:
                if i == 0:
                    target = self._ahead(p, velocity[i])
                else:
                    target = p + np.clip(
                        velocity[i] * max(self._latencies), -cfg.stride * 0.4, cfg.stride * 0.4
                    )
            if any(
                np.max(np.abs(target - c)) < cfg.half_extent - cfg.guard - cfg.stride * 0.5
                and np.max(np.abs(p - c)) < cfg.half_extent - cfg.guard
                for c in centers
            ):
                continue
            snapped = cfg.stride * np.floor(target / cfg.stride + 0.5)
            if np.max(np.abs(p - snapped)) >= cfg.half_extent - cfg.guard:
                snapped = cfg.stride * np.floor(p / cfg.stride + 0.5)
            if predict and self.window is not None:
                for old in self.window.centers:
                    if (
                        np.max(np.abs(old - target)) < 0.65 * cfg.stride
                        and np.max(np.abs(old - p)) < cfg.half_extent - cfg.guard
                    ):
                        snapped = np.asarray(old)
                        break
            centers.append((float(snapped[0]), float(snapped[1])))
            if len(centers) > cfg.max_regions:
                raise MemoryError("Too many independent dynamic support regions")
        return tuple(sorted(set(centers)))

    def _margin(self, xy: Vertices, centers: Centers) -> float:
        if len(xy) == len(centers) == 1:
            return self.config.half_extent - max(
                abs(float(xy[0, 0]) - centers[0][0]), abs(float(xy[0, 1]) - centers[0][1])
            )
        distance = np.abs(xy[:, None, :] - np.asarray(centers)).max(axis=2)
        return self.config.half_extent - float(distance.min(axis=1).max())

    def _request(self, centers: Centers) -> None:
        self._hit = centers in self._cache
        if self._hit:
            self.hits += 1
            self._pending = Future()
            self._pending.set_result(self._cache.pop(centers))
        else:
            self._pending = self._pool.submit(self._compiler.build, centers)

    def _accept(self, xy: Vertices, *, refresh: bool = False) -> bool:
        started = time.monotonic()
        job = self._pending
        assert job is not None
        window = job.result(timeout=self.config.timeout_s)
        self._pending = None
        if not self._hit:
            self._latencies.append(window.build_s)
        if self._margin(xy, window.centers) <= self.config.guard:
            self.rejected += 1
            return False
        previous = self.window
        moved = transfer(self.model, self.data, None if refresh else previous, window)
        if moved is None:
            self.rejected += 1
            return False
        if self._mounted is not None:
            self._mounted.rebind(window.model)
        self.window = window
        self.model, self.data = window.model, moved.data
        if previous is not None and previous.centers != window.centers:
            self._cache[previous.centers] = previous
            if len(self._cache) > self.config.cache_size:
                self._cache.popitem(last=False)
        if not refresh:
            self.swaps += 1
        self.history.append(
            Swap(
                float(self.data.time),
                window.centers,
                len(window.pieces),
                moved.contacts,
                window.build_s,
                time.monotonic() - started,
                self._hit,
                moved.max_acceleration_change,
            )
        )
        return True

    def _refresh(self) -> None:
        if self._closed:
            raise RuntimeError("Stream is closed")
        if self._pending is not None:
            # A reset invalidates even a failed request. A running job can
            # finish in the single worker, but its model must never be adopted.
            self._pending.cancel()
            self._pending = None
        xy = self.data.qpos[self._root_q]
        key = self._targets(xy, predict=False)
        if self.window is None or self.window.centers != key:
            self._request(key)
            if not self._accept(xy, refresh=True):
                raise RuntimeError("Could not establish collision coverage")
        self._check_at = 0.0

    def reset(self) -> None:
        super().reset()
        self._roots()
        self._refresh()

    def place(self, body: str, pose: tuple[float, ...]) -> None:
        # A failed load for a new pose must leave the previous scene usable.
        saved = mj.MjData(self.model)
        mj.mj_copyData(saved, self.model, self.data)
        try:
            super().place(body, pose)
            self._refresh()
        except (ValueError, RuntimeError, OSError, MemoryError) as error:
            self._pending = None
            self.data = saved
            raise ValueError(f"Unable to place {body} with collision coverage: {error}") from error

    def _update(self) -> None:
        if self._closed or self.window is None:
            raise RuntimeError("Stream is not running")
        xy = self.data.qpos[self._root_q]
        margin = self._margin(xy, self.window.centers)
        self.min_margin = min(self.min_margin, margin)
        cfg = self.config
        if margin <= cfg.guard:
            raise RuntimeError("Reached guard band of resident collision")
        speed = float(np.max(np.abs(self.data.qvel[self._root_v])))
        stopping_margin = cfg.guard + max(0.2 * cfg.stride, 2 * speed * self.timestep)
        urgent = margin <= stopping_margin
        if self._pending is not None and (urgent or self._pending.done()):
            if not self._pending.done():
                self.waits += 1
            self._accept(xy)
        if urgent and self._margin(xy, self.window.centers) <= stopping_margin:
            # A sharp turn or a slow loader can invalidate an in-flight
            # prediction. Stop simulated time here until coverage is safe.
            self._request(self._targets(xy, predict=False))
            self.waits += 1
            if (
                not self._accept(xy)
                or self._margin(xy, self.window.centers) <= cfg.guard + speed * self.timestep
            ):
                raise RuntimeError("No safe handoff at the streaming boundary")
        if self._pending is None and self.data.time >= self._check_at:
            self._check_at = self.data.time + 0.04
            key = self._targets(xy, predict=True)
            if key != self.window.centers:
                self._request(key)

    def _integrate(self) -> None:
        self._update()
        before = self.data.time
        super()._integrate()
        # MuJoCo may automatically reset an unstable plant. A reset would
        # silently invalidate both the Sim2 clock and the resident windows.
        if not math.isclose(self.data.time - before, self.timestep, rel_tol=1e-6, abs_tol=1e-10):
            raise RuntimeError("MuJoCo clock discontinuity during streamed integration")

    def close(self) -> None:
        self._closed = True
        self._pool.shutdown(wait=True, cancel_futures=True)
        self._cache.clear()
        super().close()
