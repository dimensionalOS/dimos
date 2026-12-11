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

"""G1 support classification from coherent, measured simulator contact snapshots."""

import math

from pydantic import BaseModel, ConfigDict, Field

from dimos.sim2.contacts import ContactSnapshot


class G1SupportState(BaseModel):
    """No root/contact estimate is substituted for this simulator-truth sample."""

    model_config = ConfigDict(frozen=True, allow_inf_nan=False)

    ts: float
    entity: str
    root_height: float | None
    root_speed: float = Field(ge=0)
    quaternion_wxyz: tuple[float, float, float, float]
    left_support_n: float = Field(ge=0)
    right_support_n: float = Field(ge=0)
    nonfoot_contact_n: float = Field(ge=0)
    reason: str | None = None

    @classmethod
    def from_contacts(cls, snapshot: ContactSnapshot) -> "G1SupportState":
        """Only upward static-surface foot contacts count as unloaded support.

        Robot self-contact is counted once; foot-wall loads and contact with a
        movable object are not treated as ground support. Points and root use
        the same world frame, so standing height does not assume world-floor Z=0.
        """
        if snapshot.backend != "mujoco":
            raise ValueError("G1 transfer support is qualified only for measured MuJoCo forces")
        prefix = snapshot.entity + "/"
        feet = {prefix + f"{side}_ankle_roll_link": side for side in ("left", "right")}
        support = {"left": 0.0, "right": 0.0}
        elevations: list[tuple[float, float]] = []
        other = 0.0
        for contact in snapshot.contacts:
            a, b = contact.body_a, contact.body_b
            normal_z = contact.normal_on_b[2]
            side = feet.get(a) if b == "world" and -normal_z >= 0.9 else None
            if side is None and a == "world" and normal_z >= 0.9:
                side = feet.get(b)
            if side is not None:
                vertical = abs(normal_z) * contact.normal_force_n
                support[side] += vertical
                if vertical > 0:
                    elevations.append((contact.point[2], vertical))
            elif a.startswith(prefix) or b.startswith(prefix):
                other += contact.normal_force_n
            else:
                raise ValueError("Contact snapshot contains contacts unrelated to its robot")
        reason = None
        height = None
        if not elevations or min(support.values()) < 10:
            reason = "Both feet need measured upward support"
        elif max(z for z, _ in elevations) - min(z for z, _ in elevations) > 0.02:
            reason = "Uneven support surfaces are not qualified for transfer"
        else:
            floor_z = sum(z * force for z, force in elevations) / sum(
                force for _, force in elevations
            )
            height = snapshot.pose[2] - floor_z
        x, y, z, w = snapshot.pose[3:]
        if abs(x * x + y * y + z * z + w * w - 1) > 0.002:
            raise ValueError("Support root orientation is not a unit quaternion")
        return cls(
            ts=snapshot.ts,
            entity=snapshot.entity,
            root_height=height,
            root_speed=math.sqrt(sum(v * v for v in snapshot.velocity[:3])),
            quaternion_wxyz=(w, x, y, z),
            left_support_n=support["left"],
            right_support_n=support["right"],
            nonfoot_contact_n=other,
            reason=reason,
        )
