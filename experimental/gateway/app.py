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

import asyncio
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager, suppress

from fastapi import FastAPI, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse
from starlette.exceptions import HTTPException as StarletteHTTPException

from experimental.gateway import events
from experimental.gateway.errors import ApiError, StatusError
from experimental.gateway.routes import active, agent, catalog, cloud, history, jobs, server, web
from experimental.gateway.state import API_VERSION, State, site_dirs


def create_app(state: State, background: bool = True) -> FastAPI:
    @asynccontextmanager
    async def lifespan(_: FastAPI) -> AsyncIterator[None]:
        if background:
            watch = events.watch_blueprints(
                state.dimos_dir, site_dirs(state.dimos_dir), state.relist, state.blueprints_changed
            )
            state.background += [
                asyncio.create_task(events.watch_launch(state.bus, state.process_stats)),
                asyncio.create_task(state.uploads.work()),
                asyncio.create_task(watch),
                asyncio.create_task(events.watch_logs(state.bus, state.dimos_dir)),
                asyncio.create_task(events.watch_modules(state.bus, state.live.module_ids)),
            ]
            if state.bus.put is not None and state.bus.namespace is not None:
                # Relays the agent's events from startup; without a built client, /agent routes return 503.
                with suppress(ApiError):
                    await state.agent.start(state.dimos_dir)
        yield
        state.uploads.shutdown()
        for task in state.background:
            task.cancel()
        # awaited while the loop runs: asyncio's own shutdown also cancels a starting child's pipe setup, then waits for it forever
        children = [*state.scanner.running(), *state.jobs.tasks]
        for task in children:
            task.cancel()
        await asyncio.gather(*children, return_exceptions=True)
        await state.agent.close()

    app = FastAPI(
        title="dimos gateway",
        version=API_VERSION,
        lifespan=lifespan,
        openapi_url="/openapi.json",
        docs_url=None,
        redoc_url=None,
    )
    app.state.gateway = state

    @app.exception_handler(StarletteHTTPException)
    async def http_error(request: Request, error: StarletteHTTPException) -> JSONResponse:
        missing = error.status_code == 404
        message = f"no such route: {request.url.path}" if missing else str(error.detail)
        return JSONResponse({"error": message}, status_code=error.status_code)

    @app.exception_handler(RequestValidationError)
    async def bad_request(_: Request, error: RequestValidationError) -> JSONResponse:
        problems = "; ".join(
            f"{'.'.join(map(str, problem['loc']))}: {problem['msg']}" for problem in error.errors()
        )
        return JSONResponse({"error": f"bad request: {problems}"}, status_code=400)

    @app.exception_handler(StatusError)
    async def api_error(_: Request, error: StatusError) -> JSONResponse:
        return JSONResponse({"error": str(error)}, status_code=error.status)

    @app.exception_handler(Exception)
    async def failed(_: Request, error: Exception) -> JSONResponse:
        return JSONResponse({"error": str(error) or type(error).__name__}, status_code=500)

    for module in (server, catalog, active, history, cloud, jobs, web, agent):
        app.include_router(module.router)
    return app
