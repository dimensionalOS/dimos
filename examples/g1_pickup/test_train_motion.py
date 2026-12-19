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


from pathlib import Path

import pytest
import torch

pytest.importorskip("supervisualmimic.models")
from visual_mimic import FitState, paired_policy, train_sequences


def test_checkpoint_continues_same_sample_stream_and_decay(tmp_path: Path) -> None:
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(701)
        actor = paired_policy((8, 8), 3, 5, 2, 2)
        reference = torch.randn(10, 5)
        image = torch.randn(10, 8, 8)
        history = torch.randn(10, 2, 3)
        commands = torch.randn(10, 2)
        windows = torch.arange(10).unfold(0, 3, 1)

        def fit(steps: int, state: FitState | None = None) -> FitState:
            _, result = train_sequences(
                actor,
                reference,
                image,
                history,
                commands,
                windows,
                steps=steps,
                decay_steps=3,
                seed=3,
                batch=2,
                retention=0.1,
                objective=lambda _, u: u.square().mean(),
                resume=state,
            )
            return result

        boundary = fit(2)
        path = tmp_path / "checkpoint.pt"
        torch.save((actor.state_dict(), boundary), path)
        expected = fit(5, boundary)
        weights = {k: v.clone() for k, v in actor.state_dict().items()}

        actor = paired_policy((8, 8), 3, 5, 2, 2)
        payload, state = torch.load(path, weights_only=True)
        actor.load_state_dict(payload)
        restored = fit(5, state)
        for k, v in actor.state_dict().items():
            torch.testing.assert_close(v, weights[k], atol=0, rtol=0)
        assert torch.equal(restored["sampler"], expected["sampler"])
        assert restored["optimizer"]["param_groups"][0]["lr"] == 1e-4
