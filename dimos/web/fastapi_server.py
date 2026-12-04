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

from fastapi import FastAPI, Request
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles
import uvicorn

from dimos.core.global_config import global_config
from dimos.utils.generic import connect_host, get_local_ips

BRAND_DIR = Path(__file__).parent / "brand"
TEMPLATES_DIR = Path(__file__).parent / "templates"


class FastAPIServer:
    """Web server a module runs on its own thread; modules add their routes to `app`.

    `/` shows the Dimensional wordmark and `/brand/` serves the brand files (tokens, logo).
    """

    def __init__(self, port: int, host: str | None = None) -> None:
        self.app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)
        self.host = host if host is not None else global_config.listen_host
        self.port = port
        self._server: uvicorn.Server | None = None
        self.app.mount("/brand", StaticFiles(directory=BRAND_DIR), name="brand")
        self.app.get("/")(self.home)

    async def home(self, request: Request) -> Response:
        return FileResponse(TEMPLATES_DIR / "home.html")

    @staticmethod
    def _ensure_certs(certs_dir: Path) -> tuple[str, str]:
        """Return (cert_path, key_path), generating self-signed certs if needed.

        Browsers only allow WebXR and the phone's motion sensors on HTTPS pages.
        """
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

    def run(self, ssl: bool = False, ssl_certs_dir: Path | str | None = None) -> None:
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
            log_level="error",
            ssl_certfile=ssl_certfile,
            ssl_keyfile=ssl_keyfile,
        )
        self._server = uvicorn.Server(config)
        self._server.run()

    def shutdown(self) -> None:
        if self._server is not None:
            self._server.should_exit = True
