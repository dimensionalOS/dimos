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

"""The reset can put any subset of the five packed bodies back on the bench."""

import pytest

from dimos.evals.environments.g1_packing import PackingConfig, _bottle_poses
from dimos.evals.suites.test_g1_packing import example


@pytest.mark.parametrize("count", range(6))
def test_reset_preserves_slots_and_yaws_for_all_bottles(count: int) -> None:
    base = example()
    names = base.bodies.packed
    positions = {name: (-0.40 - 0.1 * i, 0.25) for i, name in enumerate(names[:count])}
    yaw = (0.25, 0.50, -0.75, 1.0, -1.25)
    config = PackingConfig.model_validate(
        {**base.model_dump(), "additional_loose_xy_m": positions, "packed_yaw_rad": yaw}
    )
    poses = list(_bottle_poses(config, 0.012))
    assert tuple(pose[0] for pose in poses) == (base.bodies.loose, *names)
    assert poses[0][1:] == (base.loose_xy_m, 0.751, base.bottle_yaw_rad)
    assert [pose[2] for pose in poses[1:]] == pytest.approx([0.751] * count + [0.763] * (5 - count))
    assert tuple(pose[3] for pose in poses[1:]) == yaw
    for (name, xy, _, _), offset in zip(poses[1:], base.packed_offsets_m, strict=True):
        packed = base.tote_xy_m[0] + offset[0], base.tote_xy_m[1] + offset[1]
        assert xy == positions.get(name, packed)
    assert config.observed_site == base.observed_site


@pytest.mark.parametrize(
    "placement",
    [{"other": (-0.4, 0.25)}, {"a": (-2.0, 0.25)}, {"b": (-0.40, -0.25)}],
)
def test_reset_checks_names_worktop_and_free_bottle_overlap(
    placement: dict[str, tuple[float, float]],
) -> None:
    with pytest.raises(ValueError, match="packed bodies|worktop"):
        PackingConfig.model_validate({**example().model_dump(), "additional_loose_xy_m": placement})
