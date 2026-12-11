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

from __future__ import annotations

from concurrent.futures import Future
import copy
from dataclasses import dataclass, field
import json
import os
import platform
import resource
import socket
import threading
import time
from typing import Any, ClassVar

from pydantic import Field, model_validator
import zenoh

from dimos.core.global_config import TransportBackend, ZenohMode, global_config
from dimos.protocol.service.spec import Service, SessionConfig
from dimos.protocol.service.system_configurator.zenoh import required_memlock_bytes
from dimos.protocol.service.zenoh_wire import (
    ALL_INTERFACES as ALL_INTERFACES,
    LOOPBACK_INTERFACE as LOOPBACK_INTERFACE,
    LOOPBACK_LISTEN as LOOPBACK_LISTEN,
    make_zenoh_config,
)
from dimos.utils.logging_config import setup_logger

# hat::peer warns "Gossip is disabled" on every session of a blueprint that turns
# gossip off on purpose. It is that target's only warning.
ZENOH_LOG_DIRECTIVES = (
    "zenoh=warn,zenoh_shm::watchdog::periodic_task=error,zenoh::net::routing::hat::peer=error"
)

# Process-wide (the subscriber is set once): the orchestrator warns on every failed dial
# of a connect endpoint, which a Host router redialing an absent peer repeats forever;
# _await_connect reports a missing link once for every session.
zenoh.init_log_from_env_or(f"warn,{ZENOH_LOG_DIRECTIVES},zenoh::net::runtime::orchestrator=error")

logger = setup_logger()

# Zenoh's own default port, which robot-side bridges listen on.
ROBOT_ZENOH_PORT = 7447

# Poll interval while waiting for connect endpoints to link.
_CONNECT_POLL_INTERVAL = 0.05


def split_csv(value: str) -> list[str]:
    return [item.strip() for item in value.split(",") if item.strip()]


def _default_connect_endpoints() -> list[str]:
    """Dial known robots directly instead of trusting multicast scouting.

    Many APs filter multicast between WiFi clients, so a robot reachable over
    TCP never answers a scout. An IP carrying its own port is used as given.
    """
    if global_config.transport != "zenoh":
        return []
    ips = split_csv(f"{global_config.robot_ip or ''},{global_config.robot_ips or ''}")
    robots = [f"tcp/{ip}" if ":" in ip else f"tcp/{ip}:{ROBOT_ZENOH_PORT}" for ip in ips]
    return list(dict.fromkeys(robots + split_csv(global_config.zenoh_connect)))


def _default_scouting() -> bool:
    return global_config.zenoh_scouting


def _default_scouting_interface() -> str:
    return global_config.zenoh_interface.strip()


def _default_multicast() -> bool:
    return global_config.zenoh_multicast


def _default_scout_addr() -> str:
    return global_config.zenoh_scout_addr.strip()


def _default_gossip() -> bool | None:
    return global_config.zenoh_gossip


def _default_mode() -> ZenohMode:
    return global_config.zenoh_mode


def _default_connect_timeout() -> float:
    return global_config.zenoh_connect_timeout


def _default_shm() -> bool:
    return global_config.zenoh_shm


def endpoint_addresses(endpoint: str) -> set[str]:
    """Resolve a locator to the host:port forms a live link may report.

    A locator dialed by name never matches the address the link reports.
    """
    _, _, address = endpoint.rpartition("/")
    host, _, port = address.rpartition(":")
    if not host:
        return {address}
    out = {f"{host}:{port}"}
    try:
        for info in socket.getaddrinfo(host, None):
            out.add(f"{info[4][0]}:{port}")
    except OSError:
        pass
    return out


class ZenohConfig(SessionConfig):
    transport: ClassVar[TransportBackend] = "zenoh"

    mode: ZenohMode = Field(default_factory=_default_mode)
    connect: list[str] = Field(default_factory=_default_connect_endpoints)
    # Pinned per session, never global. Only one process can hold a listen port.
    listen: list[str] = []
    # Discover peers across the network. Off keeps discovery on loopback.
    scouting: bool = Field(default_factory=_default_scouting)
    # Named interface to scout on, overriding scouting. Empty derives it.
    scouting_interface: str = Field(default_factory=_default_scouting_interface)
    # Whether multicast scouting runs at all, as opposed to how far it reaches.
    multicast: bool = Field(default_factory=_default_multicast)
    # Multicast group scouting joins. Empty takes zenoh's own. Sessions on
    # different groups never discover each other, even on the same loopback.
    scout_addr: str = Field(default_factory=_default_scout_addr)
    # Learn peers from the peers already linked, not only from the dialed ones.
    # None follows scouting.
    gossip: bool | None = Field(default_factory=_default_gossip)
    # Seconds to block in start() waiting for the connect endpoints to link.
    # Also bounds zenoh's dial retries at open. 0 skips both.
    connect_timeout: float = Field(default_factory=_default_connect_timeout, ge=0, le=86400)
    # Off when the locked-memory limit is low: shared memory then silently drops large messages.
    shm: bool = Field(default_factory=_default_shm)
    # Serve zenoh's read-only admin space (@/<zid>/...), e.g. a router's routing tables.
    # Python sessions only, native modules never see it.
    adminspace: bool = False
    # A router links to the routers it scouts. Python sessions only.
    multicast_autoconnect: bool = False
    # A router links to the routers a linked one tells it of. Python sessions only.
    gossip_autoconnect: bool = False

    @model_validator(mode="after")
    def _router_needs_a_listen_endpoint(self) -> ZenohConfig:
        """Reject a router that would fall back to 7447, the robot bridge's port."""
        if self.mode == "router" and not self.listen:
            raise ValueError(
                "zenoh router mode needs an explicit listen endpoint, e.g. "
                f"listen=['tcp/127.0.0.1:{ROBOT_ZENOH_PORT}']"
            )
        return self

    @property
    def multicast_interface(self) -> str:
        return self.scouting_interface or (ALL_INTERFACES if self.scouting else LOOPBACK_INTERFACE)

    @property
    def listen_endpoints(self) -> list[str]:
        """Where this session accepts links, pinned to loopback while discovery is.

        A session that only ever scouts loopback has no reason to be reachable
        from the LAN, so it does not offer zenoh's all-interfaces default there.
        Dialing out unpins: gossip advertises this session's locator to the
        peers behind the dialed endpoint, and a loopback locator would leave
        them unable to link back -- a router never forwards between peers.
        """
        if self.listen or self.mode == "client":
            # A client dials its router and accepts no links, so it has no
            # listener to pin in the first place.
            return self.listen
        if self.connect or self.multicast_interface != LOOPBACK_INTERFACE:
            return []
        return [LOOPBACK_LISTEN]

    @property
    def gossip_enabled(self) -> bool:
        """Gossip discovery, on unless a caller turns it off.

        Off, a peer cannot resolve the key expressions its links send it and
        drops their data with `Route data with unknown scope`.
        """
        return self.gossip if self.gossip is not None else True

    @property
    def session_key(self) -> str:
        """Every setting zenoh sees."""
        return (
            f"{self.mode}|{json.dumps(sorted(self.connect))}"
            f"|{json.dumps(sorted(self.listen_endpoints))}|{self.multicast_interface}"
            f"|{self.multicast}|{self.scout_addr}|{self.gossip_enabled}"
            f"|{self.connect_timeout}|{self.shm}|{self.adminspace}"
            f"|{self.multicast_autoconnect}|{self.gossip_autoconnect}"
        )

    def to_wire(self) -> dict[str, Any]:
        """This session as the JSON object a native module reads on stdin."""
        wire: dict[str, Any] = {
            "mode": self.mode,
            "connect": self.connect,
            "listen": self.listen_endpoints,
            "multicast": self.multicast,
            "scout_addr": self.scout_addr,
            "gossip": self.gossip_enabled,
            "interface": self.multicast_interface,
            "connect_timeout_ms": int(self.connect_timeout * 1000),
        }
        # Sent only when off, so native modules built before this setting keep starting.
        if not self.shm:
            wire["shm"] = False
        return wire


def _warn_client_single_link(config: ZenohConfig) -> None:
    """Warn when a client config lists several endpoints. Zenoh keeps one link."""
    if config.mode == "client" and len(config.connect) > 1:
        logger.warning(
            "Zenoh client mode holds a single link, traffic flows only through "
            "the first endpoint that connects",
            connect=sorted(config.connect),
        )


def _shm_memlock_shortfall(zconfig: zenoh.Config) -> tuple[int, int] | None:
    """Return ``(soft_limit, required_bytes)`` when Linux RLIMIT_MEMLOCK is too low
    for Zenoh's automatic SHM transport_optimization across all local sessions.

    When a receiving process exhausts RLIMIT_MEMLOCK while attaching a peer's
    SHM segment, zenoh silently drops the sample instead of falling back to TCP
    (eclipse-zenoh/zenoh#2788).
    """
    if platform.system() != "Linux":
        return None
    rlimit_memlock = getattr(resource, "RLIMIT_MEMLOCK", None)
    if rlimit_memlock is None:
        return None
    soft, _hard = resource.getrlimit(rlimit_memlock)
    if soft == resource.RLIM_INFINITY:
        return None
    if zconfig.get_json("transport/shared_memory/transport_optimization/enabled") != "true":
        return None
    pool_size = int(zconfig.get_json("transport/shared_memory/transport_optimization/pool_size"))
    required = required_memlock_bytes(global_config.n_workers, pool_size=pool_size)
    if soft < required:
        return (soft, required)
    return None


def _zenoh_config(config: ZenohConfig) -> zenoh.Config:
    """The zenoh session config these settings open."""
    zconfig = make_zenoh_config(config.to_wire())
    if config.shm:
        shortfall = _shm_memlock_shortfall(zconfig)
        if shortfall is not None:
            soft, required = shortfall
            zconfig.insert_json5("transport/shared_memory/transport_optimization/enabled", "false")
            logger.info(
                "Disabling Zenoh SHM transport_optimization: RLIMIT_MEMLOCK is too low "
                "for all local worker sessions; raise memlock or set zenoh_shm=False",
                memlock_mb=soft // (1024 * 1024),
                required_mb=required // (1024 * 1024),
                n_workers=global_config.n_workers,
            )
    if config.adminspace:
        zconfig.insert_json5("adminspace/enabled", "true")
    for source, on in (
        ("multicast", config.multicast_autoconnect),
        ("gossip", config.gossip_autoconnect),
    ):
        if on:
            zconfig.insert_json5(
                f"scouting/{source}/autoconnect", '{router: ["router"], peer: ["router", "peer"]}'
            )
    return zconfig


def _await_connect(session: zenoh.Session, config: ZenohConfig) -> None:
    """Block until the dialed endpoints have links.

    A session opens before its endpoints are dialed, so without this the
    first published messages have nowhere to go. Runs once per pooled
    session: a shared session that linked, or gave up, needs no second wait.
    """
    pending = {ep: endpoint_addresses(ep) for ep in config.connect}
    if not pending or config.connect_timeout <= 0:
        return
    # A client session holds one link. Zenoh dials the endpoints as
    # alternatives and keeps the first that connects.
    needed = 1 if config.mode == "client" else len(pending)
    total = len(pending)
    deadline = time.monotonic() + config.connect_timeout
    while True:
        linked = {str(link.dst).rpartition("/")[2] for link in session.info.links()}
        for endpoint in [e for e, addrs in pending.items() if addrs & linked]:
            del pending[endpoint]
        if total - len(pending) >= needed:
            return
        if time.monotonic() >= deadline:
            logger.warning(
                f"Zenoh endpoints not linked after {config.connect_timeout}s: "
                f"{sorted(pending)} - continuing, published messages may be dropped"
            )
            return
        time.sleep(_CONNECT_POLL_INTERVAL)


@dataclass
class _PooledSession:
    session: zenoh.Session
    ready: Future[None] = field(default_factory=Future)


class ZenohSessionPool:
    def __init__(self) -> None:
        self._sessions: dict[str, _PooledSession] = {}
        self._lock = threading.Lock()
        self._opened_in_pid: int | None = None

    def acquire(self, config: ZenohConfig) -> zenoh.Session:
        """Open a session for this config, or return the existing shared one."""
        key = config.session_key
        with self._lock:
            if self._opened_in_pid not in (None, os.getpid()):
                # Fail fast: both inherited sessions and new zenoh.open() calls
                # deadlock in a fork child because zenoh's process-global
                # runtime loses its threads at fork.
                raise RuntimeError(
                    f"zenoh sessions were opened in pid {self._opened_in_pid} before this "
                    "process forked; zenoh's runtime does not survive fork. "
                    "Fork or daemonize before any zenoh use."
                )
            entry = self._sessions.get(key)
            created = entry is None
            if entry is None:
                _warn_client_single_link(config)
                entry = _PooledSession(zenoh.open(_zenoh_config(config)))
                self._sessions[key] = entry
                self._opened_in_pid = os.getpid()
        # Only callers sharing this session wait for its initial link check.
        # Completion must not take the pool lock: close_all may hold it while waiting.
        if created:
            try:
                _await_connect(entry.session, config)
            except BaseException as e:
                # Release every waiter even if initialization is interrupted.
                entry.ready.set_exception(e)
                raise
            else:
                entry.ready.set_result(None)
        entry.ready.result()
        return entry.session

    def release(self, config: ZenohConfig) -> None:
        """Close and drop the pooled session for ``config``, if any."""
        with self._lock:
            entry = self._sessions.pop(config.session_key, None)
        if entry is None:
            return
        entry.ready.exception()
        try:
            entry.session.close()
        except zenoh.ZError as e:
            logger.warning(
                "Zenoh session close failed", session_key=config.session_key, error=str(e)
            )

    def _close_at_exit(self) -> None:
        """Close pooled sessions at interpreter exit, in the opening process only."""
        if self._opened_in_pid == os.getpid():
            self.close_all()

    def close_all(self) -> None:
        """Close every pooled session and empty the pool."""
        with self._lock:
            for key, entry in self._sessions.items():
                # Wait for initialization, including failures already raised to callers.
                # Keep the session itself so a failed link check cannot leak it.
                entry.ready.exception()
                # A close can time out while the session still holds links to
                # unreachable peers. The pool is torn down either way.
                try:
                    entry.session.close()
                except zenoh.ZError as e:
                    logger.warning("Zenoh session close failed", session_key=key, error=str(e))
            self._sessions.clear()


# Process-default pool used by production code. Constructing it opens no sessions.
default_session_pool = ZenohSessionPool()

# A session's callback threads are non-daemon, and interpreter shutdown joins
# those before atexit callbacks run -- a bare script that touched zenoh would
# hang past its last line. threading's own shutdown hook runs before the join,
# so the pool close rides that instead of atexit. Only the default pool: an
# explicitly constructed pool has an owner who closes it.
threading._register_atexit(  # type: ignore[attr-defined]
    default_session_pool._close_at_exit
)


class ZenohService(Service):
    config: ZenohConfig

    def __init__(self, *, session_pool: ZenohSessionPool | None = None, **kwargs: Any) -> None:
        # session_pool is keyword-only so it never reaches the pydantic config
        # (which is extra="forbid"). It rides the same **kwargs path as mode/connect/listen.
        super().__init__(**kwargs)
        self._session_pool = session_pool or default_session_pool
        self._session: zenoh.Session | None = None

    # Services ride into workers as blueprint config (``pubsubs=[Zenoh(...)]``): only
    # their settings cross, the far side uses the default session pool, and a copy
    # is a fresh, unstarted service. RPC services are never sent, so their
    # rpc_timeouts have no place here.
    def cbor_encode(self) -> dict[str, Any]:
        return self.config.model_dump()

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> ZenohService:
        return cls(**data)

    def __deepcopy__(self, memo: dict[int, Any]) -> ZenohService:
        return type(self).cbor_decode(copy.deepcopy(self.cbor_encode(), memo))

    def start(self) -> None:
        try:
            self._session = self._session_pool.acquire(self.config)
        except zenoh.ZError as e:
            if self.config.mode == "client":
                raise RuntimeError(
                    "zenoh client mode needs a reachable router, none at "
                    f"{self.config.connect or 'any scouted locator'}"
                ) from e
            raise
        super().start()

    @property
    def session(self) -> zenoh.Session:
        if self._session is None:
            raise RuntimeError("Zenoh session not initialized. Call start() first.")
        return self._session
