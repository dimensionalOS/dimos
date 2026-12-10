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

"""A detector call on a GPU that other processes fill for a moment."""

import pytest
import torch

from dimos.perception.localize.module import GPU_RETRIES, _on_shared_gpu


class FullGpu:
    """A GPU call that is out of memory the first ``times`` times it runs."""

    def __init__(self, times: int) -> None:
        self.left = times
        self.calls = 0

    def __call__(self) -> str:
        self.calls += 1
        if self.left > 0:
            self.left -= 1
            raise torch.cuda.OutOfMemoryError("CUDA out of memory")
        return "found"


def test_a_call_that_runs_out_of_gpu_memory_is_tried_again() -> None:
    call = FullGpu(times=2)

    assert _on_shared_gpu(call, wait_s=0.0) == "found"
    assert call.calls == 3


def test_a_gpu_that_stays_full_fails_after_the_retries() -> None:
    call = FullGpu(times=GPU_RETRIES + 1)

    with pytest.raises(torch.cuda.OutOfMemoryError):
        _on_shared_gpu(call, wait_s=0.0)
    assert call.calls == GPU_RETRIES + 1


def test_another_error_is_not_tried_again() -> None:
    calls = []

    def call() -> None:
        calls.append(1)
        raise ValueError("no such camera")

    with pytest.raises(ValueError):
        _on_shared_gpu(call, wait_s=0.0)
    assert len(calls) == 1
