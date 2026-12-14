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

"""DimOS episode loop for RoboDojo's eval client (XPolicyLab policy ``DimOS``).

Runs inside the simulator's process and imports nothing from dimOS; the agent lives in the
policy server (``setup_eval_policy_server.sh``: ``arx-x5-robodojo-harness``, whose
``RoboDojoConnection`` serves this protocol, in dimOS's own environment). Per step it sends the
observation, with the step count and step limit added, and asks for an action:

* a list of one joint action: take it;
* ``[{"dimos": "wait"}]``: the agent is thinking; ask again without stepping the simulator;
* ``[]``: the agent has finished; run RoboDojo's final check now (a plain return would skip it).
"""

from typing import Any

WAIT = [{"dimos": "wait"}]


def _status(env: Any) -> dict[str, Any]:
    counts: Any = getattr(env, "take_action_cnt", None)
    try:
        step: int | None = int(counts[0])
    except (TypeError, IndexError, ValueError):
        step = None
    return {
        "step": step,
        "step_limit": getattr(env, "step_lim", None),
        "task_name": getattr(env, "task_name", None),
    }


def _observation(env: Any) -> dict[str, Any]:
    obs = env.get_obs()
    extra = dict(obs.get("additional_info") or {})
    extra["dimos"] = _status(env)
    return {**obs, "additional_info": extra}


def _end_now(env: Any) -> None:
    """Ask RoboDojo to score the scene as it stands (its final check), ending the episode."""
    if env.is_episode_end() or not hasattr(env, "success"):
        return
    for index in env.get_running_env_idx_list():
        env.success[index] = False
    env.is_episode_end()


def _verdict(env: Any) -> dict[str, Any]:
    status = _status(env)
    success = getattr(env, "success", None)
    if success is not None:
        status["success"] = bool(success[0])
    return status


def eval_one_episode(TASK_ENV: Any, model_client: Any) -> None:
    model_client.call(func_name="reset")
    while not TASK_ENV.is_episode_end():
        model_client.call(func_name="update_obs", obs=_observation(TASK_ENV))
        actions = model_client.call(func_name="get_action")
        while actions == WAIT:
            actions = model_client.call(func_name="get_action")
        if not actions:
            _end_now(TASK_ENV)
            break
        for action in actions:
            TASK_ENV.take_action(action)
            if TASK_ENV.is_episode_end():
                break
    # The verdict is logged after the episode; the agent never sees it during the episode.
    model_client.call(func_name="trial_end", obs=_verdict(TASK_ENV))


def eval_one_episode_batch(TASK_ENV: Any, model_client: Any) -> None:
    raise NotImplementedError(
        "DimOS evaluates one environment per policy server (eval_batch: false)"
    )
