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

"""Cross-process loopback using the same isolation, reliable QoS and handshake as November."""

from __future__ import annotations

from contextlib import ExitStack
import json
import multiprocessing as mp
from multiprocessing.connection import Connection
import socket
import struct
import sys
import threading
import time
from typing import Any
from uuid import uuid4

from demo_probe import Case
from demo_state import PIM, ns
import numpy as np

from dimos.protocol.pubsub.impl.zenohpubsub import QOS_NEVER_DROP, Topic, ZenohPubSubBase
from dimos.protocol.service.zenohservice import ZenohSessionPool

HEADER = struct.Struct(">QQQd")


def session(stack: ExitStack, endpoint: str, listen: bool) -> ZenohPubSubBase:
    pool = ZenohSessionPool()
    stack.callback(pool.close_all)
    bus = ZenohPubSubBase(
        session_pool=pool,
        mode="peer",
        listen=[endpoint] if listen else [],
        connect=[] if listen else [endpoint],
        scouting=False,
        multicast=False,
        gossip=False,
        connect_timeout=0 if listen else 5,
    )
    bus.start()
    stack.callback(bus.stop)
    return bus


def sub(pipe: Connection, endpoint: str, topic: str) -> None:
    cond = threading.Condition()
    cases = {}
    rows = []
    errors = []
    current = 0

    def read(data: bytes, _topic: Any) -> None:
        run, seq, sent, check = HEADER.unpack_from(data)
        if run != current:
            return
        try:
            arrived = ns()
            root, joints = case.read(data[HEADER.size :])
            value = float(np.mean(root[:, 0]))
            finish = ns()
            with cond:
                if seq == 0:
                    if not cases["ready"]:
                        cases["ready"] = True
                        pipe.send("ack")
                else:
                    rows.append((seq, finish - sent, finish - arrived, abs(value - check)))
                cond.notify_all()
        except BaseException as e:
            with cond:
                errors.append(repr(e))
                cond.notify_all()

    with ExitStack() as stack:
        bus = session(stack, endpoint, False)
        bus.subscribe(Topic(topic), read)
        pipe.send("ok")
        while True:
            args = pipe.recv()
            if args is None:
                break
            run, cfg = args
            c = object.__new__(Case)
            c.roots = cfg["roots"]
            c.jnames = cfg["jnames"]
            c.root_ids = np.array(list(c.roots.values()), dtype=int)
            c.kind = cfg["kind"]
            c.nb = cfg["nb"]
            c.revision = cfg["rev"]
            c.offset = c.root_ids - 1
            if not PIM:
                from dimos.packages.sim2.protocols.sim import WorldMirror

                c.mirror = WorldMirror()
                c.ridx = c.jidx = None
            with cond:
                rows = []
                errors = []
                case = c
                cases["ready"] = False
                current = run
            pipe.send("ready")
            total = pipe.recv()
            with cond:
                cond.wait_for(
                    lambda rows=rows, total=total, errors=errors: (rows and rows[-1][0] >= total)
                    or errors,
                    timeout=3,
                )
                current = 0
                pipe.send(dict(rows=rows, err=errors))


def get(pipe: Connection, timeout: float = 15) -> Any:
    if not pipe.poll(timeout):
        raise TimeoutError("No subscriber response")
    return pipe.recv()


class Bus:
    def __init__(self, n: int, stack: ExitStack) -> None:
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            ep = "tcp/127.0.0.1:" + str(sock.getsockname()[1])
        self.bus = session(stack, ep, True)
        topic = "dimos/state-experiment/" + uuid4().hex
        self.topic = Topic(topic, qos=QOS_NEVER_DROP)
        self.pairs = []
        self.run_id = 0
        ctx = mp.get_context("spawn")
        for _ in range(n):
            a, b = ctx.Pipe()
            p = ctx.Process(target=sub, args=(b, ep, topic), daemon=True)
            p.start()
            b.close()
            self.pairs.append((p, a))
        stack.callback(self.close)
        for _, pipe in self.pairs:
            assert get(pipe) == "ok"

    def close(self) -> None:
        for p, a in self.pairs:
            if p.is_alive():
                try:
                    a.send(None)
                except (EOFError, BrokenPipeError):
                    pass
        for p, a in self.pairs:
            p.join(3)
            if p.is_alive():
                p.terminate()
                p.join()
            a.close()

    def trial(self, c: Case, kind: str, hz: int, count: int, repeat: int) -> dict[str, Any]:
        self.run_id += 1
        run = self.run_id
        for _, pipe in self.pairs:
            pipe.send(
                (run, dict(roots=c.roots, jnames=c.jnames, kind=kind, nb=c.nb, rev=c.revision))
            )
        for _, pipe in self.pairs:
            assert get(pipe) == "ready"
        c.start(kind)
        start = [1200, 2050, 3360][repeat] if c.kitchen else 100 * repeat + 10
        c.state(start - 1, 0.01)
        first = c.capture().lcm_encode()
        waiting = set(a for _, a in self.pairs)
        due = time.monotonic() + 5.0
        while waiting:
            if time.monotonic() > due:
                raise TimeoutError("First packet")
            self.bus.publish(self.topic, HEADER.pack(run, 0, ns(), 0.0) + first)
            for a in list(waiting):
                if a.poll(0.025):
                    assert a.recv() == "ack"
                    waiting.remove(a)
        # No subscribers are registered on any other network interface.
        stride = 500 / hz if c.kitchen else 1
        rows = []
        began = ns()
        for seq in range(1, count + 1):
            c.state(start + round((seq - 1) * stride), 0.01)
            check = float(np.mean(c.d.xpos[c.root_ids, 0]))
            t = ns()
            payload = c.capture().lcm_encode()
            enc = ns()
            self.bus.publish(self.topic, HEADER.pack(run, seq, t, check) + payload)
            after = ns()
            deadline = began + round(seq * 1e9 / hz)
            rows.append([seq, enc - t, after - enc, len(payload), after - deadline])
            if deadline > after:
                time.sleep((deadline - after) / 1e9)
        elapsed = ns() - began
        for _, a in self.pairs:
            a.send(count)
        receivers = [get(a) for _, a in self.pairs]
        for x in receivers:
            assert not x["err"], x["err"]
            assert x["rows"], x
            assert max(row[3] for row in x["rows"]) < 1.1e-6
        return dict(
            case=c.case,
            kind=kind,
            hz=hz,
            count=count,
            elapsed=elapsed,
            repeat=repeat,
            receivers=receivers,
            readers=len(self.pairs),
            sent=rows,
        )


if __name__ == "__main__":
    with ExitStack() as stack:
        c = None
        buses = {}
        print(json.dumps("ready"), flush=True)
        for line in sys.stdin:
            x = json.loads(line)
            name = x.pop("case")
            readers = x.pop("readers")
            if c is None or c.case != name:
                c = Case(name)
            if readers not in buses:
                buses[readers] = Bus(readers, stack)
            result = buses[readers].trial(c, **x)
            print(json.dumps(result, separators=(",", ":")), flush=True)
