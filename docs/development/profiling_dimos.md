# Profiling dimos

## Where the time goes

You can use py-spy to profile a particular blueprint:

```bash
uv run py-spy record --format speedscope --subprocesses -o profile.speedscope.json -- python -m dimos.cli.dimos run unitree-go2-agentic
```

Hit `Ctrl+C` when you're done. It will write a `profile.speedscope.json` file which you can upload to [speedscope.app](https://www.speedscope.app/) to visualize it.

## Measuring CPU requests

`dimos profile` measures a running stack and suggests a `cpu_request` for each module. A request is the share of time the module's Python code holds the GIL of its worker (see [Workers](/docs/usage/modules.md#workers)). CPU percent does not show that share, because work that releases the GIL counts as CPU too.

Start the stack with `--dtop` and one module per worker. `--n-workers 500` gives every shared module a worker of its own:

```bash
dimos --dtop --n-workers 500 --replay run unitree-go2 --replay-loop true
```

Let it settle and make it busy (robot moving, planner planning, agent calling skills). Then measure from another terminal:

```bash
dimos profile --seconds 60 --json go2-replay.json
```

By default, the profiler selects the most recent running local CLI stack. If there is no registered run, it uses the local coordinator that last published stats before sampling began. Use `--pid PID` to select a specific coordinator.

```
Modules                       GIL  GIL peak  CPU mean  CPU p95     PSS  Wake-up p99     max  Request  Suggested
Go2Replay                   0.033     0.045        7%       8%  487 MB       1.1 ms  1.8 ms     0.10       0.25
PGOVoxelMapper (dedicated)  0.025     0.037       19%      31%  508 MB       2.6 ms  8.2 ms     0.10       0.25
ReplanningAStarPlanner      0.006     0.013        1%       2%   79 MB       0.1 ms  2.6 ms     0.10       0.05
CostMapper                  0.008     0.011        2%       3%  447 MB       0.1 ms  1.6 ms     0.10       0.05
```

| Column | Meaning |
|--------|---------|
| `GIL`, `GIL peak` | Share of samples in which the worker held the GIL over the whole recording and in the busiest measured 10-second window. Windows start every 10 seconds, with a final window ending at the last sample. Shorter recordings use their full duration. py-spy samples 100 times a second. |
| `CPU mean`, `CPU p95` | CPU percent of the worker and its child processes, from one-second samples. |
| `PSS` | Peak proportional set size of the worker. The summary shows the largest combined worker PSS in a single snapshot. |
| `Wake-up p99`, `max` | Wake-up delays the worker reported (see [dtop](/docs/usage/cli.md#dtop)): its typical p99, and the longest delay. They are long when something holds the GIL for long stretches. |
| `Request` | Sum of the `cpu_request` of the worker's modules. |
| `Suggested` | The request this measurement supports. A suggestion requires one module on the worker throughout the recording. |

The suggestion is the GIL peak times `--scale`, rounded up to 0.05, 0.1, 0.25 or 0.5. It is `dedicated` when the result is above 0.5, or when the wake-up p99 is above 20 ms.

`--scale` is how much slower the slowest supported machine is than the one that measures. Declared requests are for a Jetson, and the default of 3 is for a dev desktop. Use `--scale 1` on a Jetson.

py-spy needs permission to trace the workers. On Linux hosts with restricted ptrace, one option is to run the stack and profiler in the same development container and grant the profiler the `SYS_PTRACE` capability for that session (Docker's `--cap-add=SYS_PTRACE`).

### Checking the declared requests

`--compare` measures nothing. It reads a report saved with `--json` and lists the modules whose `cpu_request` in the checkout is more than 2x off the one the report suggests:

```bash
dimos profile --compare go2-replay.json
```

The command reports skipped modules on stderr when it cannot find or import their local declarations.

### A busy neighbor

A loop with a fixed rate can have a small request and still suffer in a shared worker. To test it, run it in one worker with `GilBurner`, a module that holds the GIL for a set share of the time in holds of a set length. `--n-workers 1` puts all shared modules in one worker:

```bash
dimos --n-workers 1 run go2-mid360-static-tf demo-gil-burner --publish-hz 100 --gilburner.share 0.3 --gilburner.hold-ms 5
```

The static TF publisher runs without hardware. Compare the intervals between its `/tf` messages with the burner at shares of `0` and `0.3`. If sharing causes unacceptable jitter, the module needs `dedicated_worker = True`, whatever its own share is.

### Higher input rates

A module driven by its input streams has a rate where it stops keeping up. Replays have a `speed` setting to find it:

```bash
dimos --dtop --n-workers 500 --replay run unitree-go2 --go2connection.speed 2
```
