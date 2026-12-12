# Candidate contracts and execution recovery

The existing `Session` remains the owner of candidates, budgets, split/index allocation, freezing and measured results. `CommandEvaluator` invokes the project's evaluator. An optional candidate ZIP adds payload integrity and compatibility checking; it does not add another experiment runner, robot-action schema or installer.

## Ownership

| Concern | Owner | Extension point |
| --- | --- | --- |
| Hypothesis and selection | Existing agent/harness | Read evidence, submit a candidate, freeze a choice |
| Candidate/trial lifecycle | `dimos.autoresearch.session.Session` | `Callable[[Trial], Evaluation]` |
| Payload validation | `dimos.autoresearch.artifact` | Installed owner supplies runtime identity and contract bytes |
| Environment and grading | Existing `EvalRunner`, `Environment`, `EvalCase` | Task-specific environment/subject/grader |
| Robot control | Existing coordinator, tasks and hardware modules | Normal typed streams/RPCs and resource ownership |
| Multi-step routines | `dimos.orchestration` | `OrchestratorDefinition`, bound against deployed RPCs and streams |
| Recording and preparation | Collection/episode monitor, memory stores, dataprep | Existing `RecordingSchema` and action semantics |
| Model training | Existing trainer/native engine | Immutable dataset, recipe and model payload |

```mermaid
flowchart LR
    A[Existing agent] --> S[Session]
    S --> C[CommandEvaluator]
    C --> E[EvalRunner]
    E --> B[Task binding: validate candidate]
    B --> R[Existing coordinator / routine / policy]
    R --> H[Hardware or simulation]
    H --> D[Recording and physical observations]
    D --> G[Fixed grader]
    G --> S
    D --> P[Maintained dataprep and native trainer]
    P --> S
```

The G1 and fixed-arm bindings do not belong in `Session`. A navigation case likewise supplies its own observation/action contract, start/goal environments, arrival and collision grading. It can call the existing navigator's `set_goal`/`cancel_goal`; no grasp, joint array or humanoid reference is required by the session or command protocol. The existing `NavigatorSpec`, arrival grading and recorded odometry are the owners to reuse, not a new navigation runner.

## Payload boundary

`pack_candidate` accepts explicitly selected files and writes a deterministic ZIP with `candidate.json`. The manifest identifies a versioned installed runtime, an entrypoint, an owner-defined contract, every payload SHA-256, exact interpreter major/minor and distribution versions, installer-recorded VCS revisions, producer source revision and optional parent artifact hashes. Model weights and configuration can therefore travel together. Include the environment lockfile as a hashed payload; the manifest is not a replacement for normal installation.

`open_candidate(path, runtime=..., contract=...)` validates the complete archive and installed dependencies before yielding an entrypoint. It rejects altered content, mismatched runtime/contract, changed VCS pins, local editable dependencies, missing payloads and noncanonical paths. Temporary extraction survives for the execution scope and is removed on failure. The archive is not an executable sandbox or an automatic dependency installer. An authorized installed binding determines how the payload is interpreted.

The runtime owner defines concrete semantics: required observations and capabilities, units, frames, quaternion convention, joint/feature order, rates, input expiry, activation, cancellation and reset. Exact contract bytes are compared intentionally. A migration or alternative contract must be an explicit owner decision. This avoids a universal action object and prevents a model trained for one ordering from silently running under another.

Use the existing native types in the binding (`JointState`, `PoseStamped`, the controller's reference type, an existing planner API). The JSON manifest describes their interpretation; it does not replace those types. Candidate configuration is immutable. Mutable progress, calibration, counters and timestamps belong to the owning execution instance.

A payload hash is content identity, not proof of quality, authorship, trusted code or deployment approval. The environment and evaluator must also be frozen and their identities retained in evidence. A valid ZIP can still contain a poor policy.

## Three different meanings of skill

* An exported `SKILL.md` is instructions and evidence for the existing agent. It does not register a robot RPC or prove a physical action completed.
* A callable robot skill is an existing `@skill` method with typed parameters, an appropriate resource/lifecycle declaration and an actual execution owner. Do not generate wrappers just because a candidate was exported.
* An executable routine is an existing orchestrator definition bound to the deployed modules. Its activity completion and cancellation must match the callee's semantics. A start RPC that returns an execution ID is only an acknowledgement. Treating that return as task success is incorrect.

Andrew's orchestrator already owns activity calls, claims, transitions, cancellation and inspection. The G1 tote start RPC is asynchronous, while orchestrator start activities can remain outstanding until their work completes. A production binding must reconcile these semantics without holding the coordinator's control lock while waiting. The prototype does not ship a qualified tote routine or advertise one to an agent. The existing arm code-policy API remains the owner for general generated arm programs; the bounded raw-arm eval subject is a fixed control-boundary test, not a replacement program executor.

## Attempts and recovery

Each attempt gets `attempt.json` before the evaluator is called, with its `Trial`, start time and status. Successful evaluations record their score once. Exceptions retain a failed receipt. Abrupt process exit leaves a running receipt. Both block further executions across the session until reconciled, including executions of another candidate. The original logs and receipt remain; a retry uses a new directory.

`dimos autoresearch results SESSION CANDIDATE` includes attempts. `status` includes unresolved attempts. After the executor/operator establishes that the previous action is stopped and the reset is appropriate, record that evidence:

```sh no-result
dimos autoresearch recover SESSION CANDIDATE ATTEMPT_DIRECTORY --evidence 'Verified executor stopped and scene reset; evidence path ...'
```

`Session.confirm_recovery` records this reconciliation; it does not itself stop a robot or prove the supplied statement. It refuses an empty note, the wrong candidate/attempt and a concurrent execution. A process kill is not an actuator acknowledgement. Hardware executors still need their own measured stop and reset behavior. Do not automate recovery by merely waiting or retrying the command.

Attempt wall time and session-process CPU time are recorded. The latter excludes child processes and GPU work. Evaluators should put additional measurements in `Evaluation.evidence`; zero model calls must not be presented as zero total research cost. Deterministic reference programs use neutral trace events, not invented model responses or token usage.

## Integration status

This extends the collaborative autoresearch work in PR5513 without rewriting its history. Evals bridging and physical grading are separate owner changes. A source checkout exercising two branches through a subprocess is a temporary integration arrangement, not a released package. Candidate validation does not make an unpublished runtime installable: merge dependencies, pin the normal package/source installation and repeat qualification in that environment before claiming a portable release.
