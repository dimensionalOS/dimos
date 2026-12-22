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

import threading

import pytest

pytest.importorskip("pxr")

from dimos.utils.usd_utils import pxr as usd_pxr


def test_a_stage_that_fails_to_open_is_logged_with_the_opens_running_beside_it(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A Pcp error seen once under parallel module deploys was not reproduced since: when an open fails, the log says
    which other opens were in flight, so the next one can be traced."""
    logged: list[dict] = []

    class Logger:
        def error(self, event: str, **fields: object) -> None:
            logged.append({"event": event, **fields})

    monkeypatch.setattr("dimos.utils.logging_config.setup_logger", lambda *a, **k: Logger())
    entered, release = threading.Event(), threading.Event()
    real = usd_pxr.layer_from

    def slow_layer(pxr, usd, what, root):  # type: ignore[no-untyped-def]
        if what == "the slow one":
            entered.set()
            release.wait(5)
        return real(pxr, usd, what, root)

    monkeypatch.setattr(usd_pxr, "layer_from", slow_layer)
    slow = threading.Thread(
        target=usd_pxr.open_stage, args=('#usda 1.0\ndef Xform "a" {}\n', "the slow one")
    )
    slow.start()
    assert entered.wait(5)
    from pxr import Tf

    with pytest.raises((ValueError, Tf.ErrorException)):
        usd_pxr.open_stage("not a usd layer", "the broken one")
    release.set()
    slow.join(5)
    assert len(logged) == 1 and logged[0]["what"] == "the broken one"
    assert [entry["what"] for entry in logged[0]["concurrent_opens"]] == ["the slow one"]
    assert not usd_pxr._opening, "an open was never cleared"
