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

"""Smoke test of an installed dimos-models.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
No model is loaded, so nothing is downloaded.
"""

from importlib.util import find_spec

import torch

from dimos.models.embedding.clip import CLIPModel
from dimos.models.vl.create import create
from dimos.perception.detection.detectors.dfine import DFineDetector
from dimos.perception.detection.detectors.yolo import Yolo2DDetector

if __name__ == "__main__":
    print(
        f"torch {torch.__version__}, CUDA {'found' if torch.cuda.is_available() else 'not found'}"
    )
    for name in (CLIPModel, DFineDetector, create):
        assert name.__module__.startswith("dimos.")

    # Ultralytics is AGPL-3.0 and comes only with the extra. The detector names it.
    assert find_spec("ultralytics") is None
    try:
        Yolo2DDetector()
    except ImportError as error:
        print(error)
        assert "pip install 'dimos-models[yolo]'" in str(error)
    else:
        raise AssertionError("the YOLO detector loaded without Ultralytics")
