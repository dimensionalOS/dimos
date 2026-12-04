# 11. Checks that need the network

This is the only chapter with the network on. It tests the LLM agent, which talks to OpenAI. Do it after all offline chapters and before [6.8](06_installation.md#68-nothing-was-written-into-the-image).

It needs `OPENAI_API_KEY` in `.env` in the checkout root. Without it, every check of this chapter is `NOT RUN` with the reason "no OPENAI_API_KEY". The checks cost a few cents.

An LLM does not answer the same way every time. So the pass lists here ask for little: that an answer comes back, and that a tool was called. They do not ask for a wording.

The service can also refuse. If the log of a failed step has `AuthenticationError`, `RateLimitError`, `insufficient_quota` or `APIConnectionError`, the key or OpenAI is the problem, not the image. Then the checks of this chapter are `NOT RUN` with that line as the reason.

## Before the checks

Copy the one key into the VM and turn the network on. `.env` in the working directory is where an installed image reads its keys.

```bash
# host
grep '^OPENAI_API_KEY=' .env | release/app-image-testing/vm/vm.sh ssh ait 'umask 077; cat > ~/work/.env; wc -l < ~/work/.env'
```

Wait up to 60 s.

```bash
# vm
sh ~/ait/network.sh on
ping -c 1 -W 3 1.1.1.1 > /dev/null 2>&1; echo "ping exit=$?"
```

Wait up to 60 s.

The first block must print `1` and the second `ping exit=0`. If not, stop: the chapter is `NOT RUN`.

## 11.1 The agent answers and speaks

From release checks 2.2 (the agentic blueprint), 7.1 (request tracing with a provider) and 9.4 (`agent-send`), in simulation. Time: about 4 minutes.

The agentic stack starts with the key from `.env`, the agent reaches its model, answers a message, and each LLM call is written to the trace folder. Speech goes through OpenAI and the image's own PortAudio.

1. Start the stack.

   ```bash
   # vm
   cd ~/work
   rm -rf ~/work/trace
   dimos --viewer none --simulation run unitree-go2-agentic --daemon --agent.trace-dir ~/work/trace > start.log 2>&1; echo "start exit=$?"
   dimos log --all | grep -c "Agent model ready"
   dimos log --all | grep -c "Starting Whisper transcription service"
   ```

   Wait up to 300 s. It took 29 s.

2. Call the speech skill directly. This does not involve the LLM.

   ```bash
   # vm
   cd ~/work
   dimos mcp call speak --arg text="AppImage test" --timeout 120 > speak.txt 2>&1; echo "speak exit=$?"; cat speak.txt
   ```

   Wait up to 150 s. It took 4 s.

3. Send a message to the agent and wait up to 120 s for its answer.

   ```bash
   # vm
   cd ~/work
   dimos agent-send "say hello"; echo "send exit=$?"
   for i in $(seq 1 24); do sleep 5; dimos log --all | grep -q "Agent message  msg_type=ai" && break; done
   dimos log --all | grep -c "Agent message  msg_type=human content=say hello"
   dimos log --all | grep -c "Agent message  msg_type=ai"
   ls ~/work/trace | grep -c -- "-request.json"
   ls ~/work/trace | grep -c -- "-response.json"
   ```

   Wait up to 240 s. It took 30 to 160 s.

Leave the stack running for 11.2.

Pass:

- Step 1: `start exit=0`, then `1` and `1`.
- Step 2: `speak exit=0` and `speak.txt` is `Spoke: AppImage test`.
- Step 3: `Message sent to agent: say hello` and `send exit=0`. Then the four counts are at least `1` each.

Known issues:

- `openai-whisper not installed, falling back to faster-whisper` in the log. The image ships faster-whisper on purpose.
- The agent may or may not call the `speak` tool for "say hello", and its last message may have no text (`Agent message  msg_type=ai` with nothing after it). All of that is fine. Step 2 is the speech check.

## 11.2 The agent moves the robot

From release checks 9.3 and 9.4, in simulation. Time: about 4 minutes. Needs the stack of 11.1 still running.

```bash
# vm
cd ~/work
dimos agent-send "move forward 1 meter"; echo "send exit=$?"
for i in $(seq 1 48); do sleep 5; dimos log --all | grep -q "MCP tool done  tool=move_to" && break; done
dimos log --all | grep "MCP tool done  tool=move_to" | tail -1 | sed 's/.*response=//'
dimos stop; echo "stop exit=$?"
```

Wait up to 420 s. It took 47 s.

Pass:

- `send exit=0`.
- A line that starts with `Navigation goal reached. Robot is at x=` with a value above -0.8. The robot starts at x=-1.0 and the baseline is -0.25 to -0.5.
- `stop exit=0`.

Known issues:

- If the agent asks a question back or calls another tool, there is no `move_to` line after 240 s. That is the LLM, not the image. Apply the retry rule: start 11.1 step 1 again and repeat this check once.

## After the checks

Remove the key and cut the network again.

```bash
# vm
dimos stop > /dev/null 2>&1
rm -f ~/work/.env
rm -rf ~/work/trace
sh ~/ait/network.sh off
ping -c 1 -W 2 1.1.1.1 > /dev/null 2>&1; echo "ping exit=$?"
```

Wait up to 60 s.

The last line must not be `ping exit=0`. If it is, run the block again and say so in the report: the rest of the run must be offline.

## Left out

- **Release check 4.2, agentic cockpit.** The typed chat and the talk button need a browser and a microphone. `agent-send` is covered by 11.1.
- **Release check 7.1, Ollama and Hugging Face backends.** Ollama is not in the image, and the local Hugging Face model needs a GPU and a download.
- **Release check 7.2, tool streams and capability conflicts.** The result depends on how the LLM words three tool calls.
- **Release check 10.1, G1 agent in simulation.** The blueprint `unitree-g1-agentic-sim` no longer exists (`dimos list` does not have it). The release plan is out of date there.
