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

import asyncio
from collections.abc import AsyncIterator, Mapping
from queue import Empty, Queue

from fastapi import File, Form, HTTPException, Request, UploadFile
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse, Response
from fastapi.templating import Jinja2Templates
from reactivex import Observable, operators as ops
from reactivex.disposable import CompositeDisposable
from reactivex.subject import Subject
from sse_starlette.sse import EventSourceResponse

from dimos.stream.audio.base import AudioEvent
from dimos.stream.audio.decode import decode_audio_bytes
from dimos.utils.logging_config import setup_logger
from dimos.web.fastapi_server import TEMPLATES_DIR, FastAPIServer

logger = setup_logger()


class RobotWebInterface(FastAPIServer):
    """The agent chat page: questions typed on it come out on `query_stream`.

    `text_streams` are shown live on the page, and recorded voice clips go to `audio_subject`.
    """

    def __init__(
        self,
        port: int = 5555,
        host: str | None = None,
        text_streams: Mapping[str, Observable[str]] | None = None,
        audio_subject: Subject[AudioEvent] | None = None,
    ) -> None:
        super().__init__(host=host, port=port)
        self.app.add_middleware(
            CORSMiddleware,
            allow_origins=["*"],
            allow_credentials=True,
            allow_methods=["*"],
            allow_headers=["*"],
            expose_headers=["*"],
        )
        self.templates = Jinja2Templates(directory=TEMPLATES_DIR)
        self.text_streams = dict(text_streams or {})
        self.audio_subject = audio_subject
        self.query_subject: Subject[str] = Subject()
        self.query_stream = self.query_subject.pipe(ops.share())
        self._text_queues: dict[str, Queue[str | None]] = {}
        self._subscriptions = CompositeDisposable()
        for key, stream in self.text_streams.items():
            self._buffer_text_stream(key, stream)
        self.app.post("/submit_query")(self._submit_query)
        self.app.post("/upload_audio")(self._upload_audio)
        self.app.get("/text_stream/{key}")(self._text_stream)

    def _buffer_text_stream(self, key: str, stream: Observable[str]) -> None:
        queue: Queue[str | None] = Queue(maxsize=100)
        self._text_queues[key] = queue
        self._subscriptions.add(
            stream.subscribe(
                on_next=queue.put,
                on_error=lambda _: queue.put(None),
                on_completed=lambda: queue.put(None),
            )
        )

    async def home(self, request: Request) -> Response:
        return self.templates.TemplateResponse(
            request,
            "agent_chat.html",
            {
                "text_stream_keys": list(self.text_streams),
                "has_voice": self.audio_subject is not None,
            },
        )

    async def _submit_query(self, query: str = Form(...)) -> JSONResponse:
        if not query:
            return JSONResponse({"success": False, "message": "No query provided"})
        try:
            self.query_subject.on_next(query)
        except Exception as e:
            logger.exception("Failed to forward a query from the chat page")
            return JSONResponse(
                status_code=500, content={"success": False, "message": f"Server error: {e!s}"}
            )
        return JSONResponse({"success": True, "message": "Query received"})

    async def _upload_audio(self, file: UploadFile = File(...)) -> JSONResponse:
        if self.audio_subject is None:
            return JSONResponse(
                status_code=400, content={"success": False, "message": "Voice input not configured"}
            )
        event = decode_audio_bytes(await file.read())
        if event is None:
            return JSONResponse(
                status_code=400, content={"success": False, "message": "Unable to decode audio"}
            )
        try:
            self.audio_subject.on_next(event)
        except Exception as e:
            logger.exception("Failed to process uploaded audio")
            return JSONResponse(status_code=500, content={"success": False, "message": str(e)})
        logger.info("Received audio", seconds=round(event.data.shape[0] / event.sample_rate, 2))
        return JSONResponse({"success": True})

    async def _text_stream(self, key: str) -> EventSourceResponse:
        queue = self._text_queues.get(key)
        if queue is None:
            raise HTTPException(status_code=404, detail=f"Text stream '{key}' not found")
        return EventSourceResponse(self._text_events(key, queue))

    @staticmethod
    async def _text_events(key: str, queue: Queue[str | None]) -> AsyncIterator[dict[str, str]]:
        while True:
            try:
                text = queue.get_nowait()
            except Empty:
                yield {"event": "ping", "data": ""}
                await asyncio.sleep(0.1)
                continue
            if text is None:
                return
            yield {"event": "message", "id": key, "data": text}

    def shutdown(self) -> None:
        super().shutdown()
        self._subscriptions.dispose()
