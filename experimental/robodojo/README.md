# RoboDojo with the dimOS robot API

Runs RoboDojo's ARX X5 benchmark tasks with a dimOS agent: the `arx-x5-robodojo-harness` blueprint
serves RoboDojo's policy websocket (`RoboDojoConnection`), and an agent gateway holds one
robot-use conversation (profile `robot-use`) per task. See [docs/usage/agent/robot_use.md](/docs/usage/agent/robot_use.md).

- `policy/`: the XPolicyLab policy (`DimOS`) RoboDojo's eval client loads. `deploy.py` runs in the
  simulator's process and imports nothing from dimOS; `setup_eval_policy_server.sh` starts one
  episode's policy server with `run_harness_episode.py`.
- `install_dimos_policy.sh <RoboDojo checkout>`: builds dimOS's environment and SAM 3's, and copies
  `policy/` into the checkout's `XPolicyLab/policy/DimOS/`.
- `run_harness_episode.py`: one episode: the blueprint, an agent gateway, the task, and TaskDone
  when the conversation ends.
- `models.json`: adds the Vertex Gemini models the harness uses to pi-ai's Vertex provider.
- `demo_scripted_episode.py`: one scripted pick through the whole harness stack on the fake RoboDojo
  env (no simulator, no model, no GPU), over RoboDojo's real websocket protocol. Its printout is the
  baseline that changes to the stack are compared against.

```bash
experimental/robodojo/install_dimos_policy.sh ~/RoboDojo
python experimental/robodojo/demo_scripted_episode.py --robodojo ~/RoboDojo
```

The policy server needs, in its environment, `GOOGLE_APPLICATION_CREDENTIALS` (a Vertex
service-account file) and `SAM3SEGMENTATION__MODEL_PATH` (the SAM 3 checkpoint), and Node 24 or 26
on `PATH`.
