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

from pathlib import Path
import sys

import pytest

from dimos.core.module import ModuleBase
from dimos.utils.optional_dependencies import check_imports


def test_check_imports_does_not_load_the_package(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    vendor = tmp_path / "vendor_sdk"
    vendor.mkdir()
    (vendor / "__init__.py").write_text("raise RuntimeError('imported')\n")
    (vendor / "api").mkdir()
    (vendor / "api/messages.py").touch()
    monkeypatch.syspath_prepend(tmp_path)
    check_imports(ModuleBase, "vendor_sdk.api.messages")
    with pytest.raises(ModuleNotFoundError, match=r"vendor_sdk.api.missing"):
        check_imports(ModuleBase, "vendor_sdk.api.missing")
    assert "vendor_sdk" not in sys.modules
