# Vision-language models on a Unitree Go2

Ask a local vision-language model about the live camera view on a Unitree Go2. The agent requests one frame at a time.

## How the agent gets a frame

The [`unitree-go2-agentic-ollama` blueprint](/packages/dimos-unitree/python/dimos/robot/unitree/go2/blueprints/agentic/unitree_go2_agentic_ollama.py) connects the [built-in skills](/packages/dimos-unitree/python/dimos/robot/unitree/go2/blueprints/agentic/_common_agentic.py) to `McpServer` and an `Agent` configured with `ollama:qwen3-vl:8b`. The model runs on the Ollama host, not necessarily on the robot.

Before the first question, check that `qwen3-vl:8b` appears in the Ollama host's model list. The blueprint's startup check only verifies that Ollama responds.

When the agent calls [`observe()`](/packages/dimos-agents/python/dimos/agents/skills/observe_skill.py), `ObserveSkill` waits for the next frame on `color_image`. It returns one image, not a video stream. If no frame arrives within five seconds, the skill raises `TimeoutError`.

## Which interface to use

- **A question during a conversation:** ask the [agent](/packages/dimos-agents/docs/capabilities/agents/index.md) to use `observe()` and describe the scene. The skill supplies the image; the model interprets it.
- **Questions from another module:** [`VLMAgent`](/packages/dimos-agents/python/dimos/agents/vlm_agent.py) answers `query_stream` questions on `answer_stream` using the latest frame. Before the first image it replies `No image available yet.` By default it sends the question and frame to OpenAI's `gpt-4o`. For inference on the Ollama host, set `model="ollama:qwen3-vl:8b"`. `VLMAgent` requests a download if that model is missing.
- **Watch for an object:** the experimental [`PerceiveLoopSkill`](/packages/dimos-perception/python/dimos/perception/experimental/perceive_loop_skill.py) checks frames until it finds a match. Unlike `observe()`, `look_out_for` can notify the agent later.
- **Earlier observations:** [Spatial Memory](/packages/dimos-core/docs/capabilities/memory/index.md) searches recorded frames by similarity. To evaluate a model on a dataset of recorded images, use the [visual question answering tools](/packages/app/docs/usage/vqa.md) instead.

## Voice input and spoken replies

For push-to-talk, use `unitree-go2-agentic-cockpit`. [Cockpit chat](/packages/dimos-web/docs/web/cockpit.md#chat) sends microphone audio to `VoiceInput` on `audio_in`. Whisper transcribes it on the host running `VoiceInput` and may download the `base` model at startup if it isn't cached. Only the transcript goes to the agent on `human_input`.

Cockpit's default agent uses OpenAI's `gpt-5.6-luna` and requires `OPENAI_API_KEY`. Model requests can include the transcript, chat history and tool results, including a camera frame when `observe()` returns one.

The Ollama blueprint above omits `VoiceInput`. Both blueprints include `SpeakSkill`. When called, `speak(text)` sends that text to OpenAI for speech synthesis. Without `OPENAI_API_KEY`, `SpeakSkill` disables speech.

Both also include `follow_person`. By default, it sends the current camera frame and the description to Alibaba's hosted `qwen-vl-max` for initial detection, even when chat runs locally. This request requires `ALIBABA_API_KEY`. Passing a non-`None` `initial_bbox` skips this request. A label or `initial_image` alone does not.

When `look_out_for` calls `follow_person`, pass the box and its matching frame together in the continuation's `args`: `{"query": "$label", "initial_bbox": "$bbox", "initial_image": "$image"}`. Without `initial_image`, the tracker applies the box to the latest frame, where a different person may now be in that position.
