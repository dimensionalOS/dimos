# Copyright 2027 Dimensional Inc.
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

"""Native camera tests run outside the workspace process that imports Torch."""

from collections.abc import Iterator
from concurrent.futures import ProcessPoolExecutor
import multiprocessing

import pytest


@pytest.fixture
def colmap_worker() -> Iterator[ProcessPoolExecutor]:
    # The Torch and pycolmap macOS wheels each load their own libomp. Loading
    # both into a pytest worker aborts the interpreter, even during collection.
    with ProcessPoolExecutor(
        max_workers=1, mp_context=multiprocessing.get_context("spawn")
    ) as pool:
        yield pool
