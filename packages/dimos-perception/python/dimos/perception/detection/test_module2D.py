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

import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from dimos.core.packages import MissingPackageError
from dimos.perception.detection.module2D import _default_detector

DFINE = "dimos.perception.detection.detectors.dfine"


def test_the_default_detector_loads_its_model_at_startup(monkeypatch: pytest.MonkeyPatch) -> None:
    detector = Mock()
    monkeypatch.setitem(sys.modules, DFINE, SimpleNamespace(DFineDetector=detector))

    assert _default_detector() is detector.return_value
    detector.assert_called_once_with(autostart=True)


def test_the_default_detector_names_the_package_to_install(uninstall) -> None:
    uninstall("dimos-models", DFINE)

    with pytest.raises(MissingPackageError) as error:
        _default_detector()
    assert str(error.value) == (
        "the default detector of Detection2DModule needs dimos-models: pip install dimos-models==1.2.3"
    )
