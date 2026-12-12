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

from pathlib import Path
import socket
import subprocess
import threading
import time

from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
import uvicorn

from dimos.core.global_config import global_config
from dimos.utils.generic import connect_host, get_local_ips


class TeleopWebServer:
    """The HTTPS server the phone and WebXR teleop modules put their routes on."""

    def __init__(self, port: int, host: str | None = None) -> None:
        self.app = FastAPI()
        self._server: uvicorn.Server | None = None

        # Add CORS middleware with more permissive settings for development
        self.app.add_middleware(
            CORSMiddleware,
            allow_origins=["*"],  # More permissive for development
            allow_credentials=True,
            allow_methods=["*"],
            allow_headers=["*"],
            expose_headers=["*"],
        )

        self.port = port
        self.host = host if host is not None else global_config.listen_host

    @staticmethod
    def _ensure_certs(certs_dir: Path) -> tuple[str, str]:
        """Return (cert_path, key_path), generating self-signed certs if needed.
        HTTPS is required by browsers for sensor APIs (DeviceOrientation)"""
        cert_path = certs_dir / "cert.pem"
        key_path = certs_dir / "key.pem"

        if cert_path.exists() and key_path.exists():
            return str(cert_path), str(key_path)

        certs_dir.mkdir(parents=True, exist_ok=True)
        result = subprocess.run(
            [
                "openssl",
                "req",
                "-x509",
                "-newkey",
                "rsa:2048",
                "-keyout",
                str(key_path),
                "-out",
                str(cert_path),
                "-days",
                "365",
                "-nodes",
                "-subj",
                "/CN=localhost",
            ],
            capture_output=True,
        )
        if result.returncode != 0:
            raise RuntimeError(f"Failed to generate certificates: {result.stderr.decode()}")
        return str(cert_path), str(key_path)

    def get_urls(self, path: str = "/", *, ssl: bool = False) -> list[str]:
        """Return browser URLs for the bound host, including LAN interfaces."""
        hosts = [connect_host(self.host)]
        if self.host in ("0.0.0.0", "::"):
            family = socket.AF_INET6 if self.host == "::" else socket.AF_INET
            hosts.extend(connect_host(ip) for ip, _ in get_local_ips(family=family))
        scheme = "https" if ssl else "http"
        return [f"{scheme}://{host}:{self.port}{path}" for host in dict.fromkeys(hosts)]

    def _create_server(self, ssl: bool, ssl_certs_dir: Path | str | None) -> uvicorn.Server:
        ssl_certfile = None
        ssl_keyfile = None

        if ssl:
            if ssl_certs_dir is None:
                raise ValueError("ssl_certs_dir is required when ssl=True")
            ssl_certfile, ssl_keyfile = self._ensure_certs(Path(ssl_certs_dir))

        config = uvicorn.Config(
            self.app,
            host=self.host,
            port=self.port,
            log_level="error",  # Reduce verbosity
            ssl_certfile=ssl_certfile,
            ssl_keyfile=ssl_keyfile,
        )
        self._server = uvicorn.Server(config)
        return self._server

    def run(self, ssl: bool = False, ssl_certs_dir: Path | str | None = None) -> None:
        self._create_server(ssl, ssl_certs_dir).run()

    def start_https(self, name: str, certs_dir: Path) -> threading.Thread:
        """Return only once Uvicorn has opened the listener."""
        server = self._create_server(True, certs_dir)
        server.config.load()
        thread = threading.Thread(target=server.run, daemon=True, name=name)
        thread.start()
        deadline = time.monotonic() + 10
        while thread.is_alive():
            if server.started:
                return thread
            if time.monotonic() >= deadline:
                self.shutdown()
                thread.join(timeout=3)
                raise TimeoutError(f"Timed out starting {name} on {self.host}:{self.port}")
            thread.join(timeout=0.01)
        raise RuntimeError(f"Failed to start {name} on {self.host}:{self.port}")

    def shutdown(self) -> None:
        if self._server is not None:
            self._server.should_exit = True
