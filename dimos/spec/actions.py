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

"""A robot's bounded, currently observed actions. No motor commands in this API."""

from typing import Annotated, Literal, Protocol, runtime_checkable

from pydantic import BaseModel, ConfigDict, Field, field_validator

from dimos.spec.utils import Spec

Identifier = Annotated[str, Field(pattern=r"^[a-zA-Z0-9][a-zA-Z0-9._/-]{0,95}$")]
Position = tuple[float, float, float]


class Action(BaseModel):
    """The stable part of a choice, also suitable for a saved routine."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    verb: Identifier
    target: Identifier


class ActionObject(BaseModel):
    """Observed item in the scene. Visibility alone never authorizes an action.

    An item can belong to several measured collections at once, such as
    parts on the table and parts within the sorting area. Order is the
    provider's preference for offering a repeat in the editor.
    In a loop, "item" binds to this object's target. Other roles name
    object-relative destinations, each still checked against actual offers.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    target: Identifier
    name: str
    position: Position
    distance_m: float = Field(ge=0)
    hint: str = ""
    collections: tuple[Identifier, ...] = ()
    destinations: dict[Identifier, Identifier] = Field(default_factory=dict)

    @field_validator("collections")
    @classmethod
    def unique_collections(cls, values: tuple[str, ...]) -> tuple[str, ...]:
        if len(set(values)) != len(values):
            raise ValueError("An object can appear only once in each collection")
        return values


class ActionOffer(Action):
    """An unavailable choice carries a reason instead of disappearing."""

    label: str
    object_name: str
    position: Position | None = None
    # Ordered samples of one region share a verb, region and pre/postconditions.
    # Each remains an explicit target, including when its use is blocked.
    region: Identifier | None = None
    # Polygon offsets from position in frame_id XY, in metres.
    footprint: tuple[tuple[float, float], ...] | None = Field(
        default=None, min_length=3, max_length=32
    )
    distance_m: float | None = Field(default=None, ge=0)
    reason: str | None = None
    # Declared pre/postconditions are for authoring. Execution always rechecks
    # the actual state, including evidence not represented by these labels.
    requires: tuple[Identifier, ...] = Field(min_length=1)
    produces: Identifier
    # Clients that already present this control can omit the equivalent
    # shortcut while keeping the action available for routines.
    operator_rpc: Identifier | None = None
    # Optional explanation of the skill owner's implementation. A prerequisite
    # is another concrete offer the author can include and review before saving.
    method: str | None = None
    via: Action | None = None


class ActionResult(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid")
    id: Identifier
    action: Action
    state: Literal["running", "succeeded", "failed", "cancelled"]
    phase: str
    detail: str


class Possession(BaseModel):
    """Last verified acquisition and current evidence, separate from the action receipt.

    Times are in seconds on the provider's observation clock. Finger positions
    are joint travel, not the gap between the pads. Unknown readings stay absent.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    pickup: ActionResult
    acquired_at: float
    observed_at: float
    # Identifies the action that owned this measurement, including a
    # placement that failed after its prerequisite pickup succeeded.
    observed_action_id: Identifier | None = None
    state: Literal["held", "unconfirmed", "lost", "released"]
    gripper: Identifier
    method: str
    detail: str
    grip_n: float | None = None
    support_n: float | None = None
    clearance_m: float | None = None
    tilt_deg: float | None = None
    commanded_finger_m: float | None = None
    measured_finger_m: float | None = None


class ActionContext(BaseModel):
    """A read-only observation. Anchor positions are in frame_id, in metres."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    revision: Identifier
    frame_id: str
    source: str
    age_s: float | None = Field(default=None, ge=0)
    candidate_name: str | None = None
    candidate_sha256: str | None = Field(default=None, pattern=r"^[a-f0-9]{64}$")
    state: str
    detail: str
    # A provider may reserve the current stance while manipulating a load.
    # This explains its drive rejection. Enforcement stays with the controller.
    drive_reason: str | None = None
    offers: tuple[ActionOffer, ...]
    objects: tuple[ActionObject, ...] = ()
    current: ActionResult | None = None
    possession: Possession | None = None

    def resolve(self, action: Action, revision: str) -> ActionOffer:
        """Check immediately before starting. Never retarget a stale request."""
        if revision != self.revision:
            raise ValueError("Selection expired. Check the current actions.")
        if self.current and self.current.state == "running":
            raise ValueError("An action is already running")
        for offer in self.offers:
            if (action.verb, action.target) == (offer.verb, offer.target):
                if offer.reason:
                    raise ValueError(offer.reason)
                if self.state not in offer.requires:
                    raise ValueError(f"{offer.label} requires {' or '.join(offer.requires)}")
                return offer
        raise ValueError("This action and target are unavailable")


@runtime_checkable
class ActionProvider(Spec, Protocol):
    """The skill owner validates and starts, then reports observed outcomes."""

    def action_context(self) -> ActionContext: ...
    def start_action(self, action: Action, revision: str) -> ActionResult: ...
    def cancel_action(self, action_id: str) -> ActionResult: ...
