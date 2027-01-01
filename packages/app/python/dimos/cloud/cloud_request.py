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

"""How bytes and JSON reach the cloud. Swap the implementation, keep the callers."""

from __future__ import annotations

from collections.abc import Callable, Generator, Iterable, Iterator
from contextlib import contextmanager
import json
from pathlib import Path
import re
import shutil
import sys
import threading
from typing import Any, Protocol, cast

import requests

# split each part into blocks of this size
PUT_BLOCK = 1 << 20


class UrlExpiredError(OSError):
    """A presigned URL was refused with a 403, which is how S3 answers an expired one."""


class CloudRequest(Protocol):
    def request(
        self, method: str, path: str, body: dict[str, Any] | None = None
    ) -> dict[str, Any]: ...
    def put(self, url: str, body: bytes | memoryview) -> None: ...
    def download(
        self, url: str, dst: Path, progress: Callable[[int, int], None] | None = None
    ) -> None: ...


class _Blocks:
    """A PUT body that requests can size and send one block at a time."""

    def __init__(self, body: bytes | memoryview) -> None:
        self.view = memoryview(body)

    def __len__(self) -> int:
        return len(self.view)

    def __iter__(self) -> Iterator[memoryview]:
        # split the body in to blocks so each gets its own timeout
        return (self.view[i : i + PUT_BLOCK] for i in range(0, len(self.view), PUT_BLOCK))


def _no_auth(r: requests.PreparedRequest) -> requests.PreparedRequest:
    """An auth that does nothing, which keeps requests from adding netrc credentials."""
    return r


@contextmanager
def network_faults(raised: type[Exception], what: str) -> Generator[None, None, None]:
    """Reraise a network fault as `raised`, with the message of the error underneath it."""
    # an error the caller is already handling would end the chain walked below
    handled = sys.exc_info()[1]
    try:
        yield
    # a body read from the raw stream fails with urllib3's own errors
    except (requests.RequestException, requests.exceptions.BaseHTTPError) as e:  # type: ignore[attr-defined]
        # requests puts the URL in its message, so report the error underneath
        cause: BaseException = e
        while cause.__context__ is not None and cause.__context__ is not handled:
            cause = cause.__context__
        raise raised(f"{what}: {cause}") from e


class HttpCloudRequest:
    """API calls carry the Bearer key, presigned PUTs and downloads carry no credentials. 401
    and network faults on API calls surface as RuntimeError the CLI can print verbatim."""

    def __init__(self, base_url: str, key: str, timeout: float) -> None:
        self.base_url, self.key, self.timeout = base_url.rstrip("/"), key, timeout
        self.put_sessions = threading.local()

    def request(self, method: str, path: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        with network_faults(RuntimeError, f"{method} {path}"):
            r = requests.request(
                method,
                self.base_url + path,
                data=json.dumps(body).encode() if body is not None else None,
                headers={"Authorization": f"Bearer {self.key}", "Content-Type": "application/json"},
                auth=_no_auth,
                timeout=self.timeout,
            )
        try:
            r.raise_for_status()
        except requests.HTTPError as e:
            if r.status_code == 401:
                raise RuntimeError("API key invalid or revoked — run `dimos login`") from e
            raise RuntimeError(f"{method} {path}: {r.status_code} {r.text[:300]}") from e
        return cast("dict[str, Any]", r.json())

    def put(self, url: str, body: bytes | memoryview) -> None:
        # one session per thread, so an upload worker sends all its parts over one connection
        session = getattr(self.put_sessions, "session", None)
        if session is None:
            session = self.put_sessions.session = requests.Session()
            session.auth = _no_auth
        with network_faults(OSError, "PUT failed"):
            r = session.put(
                url,
                data=cast("Iterable[bytes]", _Blocks(body)),
                headers={"Content-Type": "application/octet-stream"},
                timeout=self.timeout,
            )
        if not r.ok:
            # S3 names the reason in an XML body; the rest of it can hold signing details
            code = re.search(r"<Code>(.*?)</Code>", r.text)
            message = re.search(r"<Message>(.*?)</Message>", r.text)
            detail = f" ({code[1]}: {message[1] if message else ''})"[:300] if code else ""
            error = UrlExpiredError if r.status_code == 403 else OSError
            raise error(f"HTTP Error {r.status_code}: {r.reason}{detail}")

    def download(
        self, url: str, dst: Path, progress: Callable[[int, int], None] | None = None
    ) -> None:
        with (
            network_faults(OSError, "download failed"),
            requests.get(
                url,
                # the raw stream is saved as it arrives, so the server must not encode it
                headers={"Accept-Encoding": "identity"},
                stream=True,
                auth=_no_auth,
                timeout=self.timeout,
            ) as r,
        ):
            if not r.ok:
                raise OSError(f"HTTP Error {r.status_code}: {r.reason}")
            with dst.open("wb") as f:
                if progress is None:
                    shutil.copyfileobj(r.raw, f)
                    return
                total = int(r.headers.get("Content-Length") or 0)
                done = 0
                while chunk := r.raw.read(1 << 20):
                    f.write(chunk)
                    done += len(chunk)
                    progress(done, total)
