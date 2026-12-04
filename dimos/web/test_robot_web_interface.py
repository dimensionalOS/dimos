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

from fastapi.testclient import TestClient

from dimos.web.robot_web_interface import RobotWebInterface


def test_chat_page_forwards_questions_to_query_stream() -> None:
    chat = RobotWebInterface(port=9555)
    questions: list[str] = []
    chat.query_stream.subscribe(questions.append)
    client = TestClient(chat.app)

    assert 'id="queryForm"' in client.get("/").text
    response = client.post("/submit_query", data={"query": "go to the kitchen"})

    assert response.json() == {"success": True, "message": "Query received"}
    assert questions == ["go to the kitchen"]
