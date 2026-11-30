## Configuration and calibration

Identify which calibrations the task depends on and locate their saved artifacts. On first use, or when a change could invalidate prior verification, check the physical result the task relies on using a fresh observation and an independent reference or known condition. A loaded artifact, matching metadata, and live telemetry each answer a different question from physical accuracy. In later sessions, reuse the verification while its recorded validity conditions still hold.

Write the artifact location, a repeatable verification procedure, the acceptance criterion and its source, and the observed result here. If a required check cannot be completed, record exactly what remains unverified, what is needed to run it, and which operations depend on it. Report that limitation when giving setup status.

## Session setup

Inspect the running blueprint and relevant RPCs and streams. Use fresh observations to establish starting conditions. When you discover a working startup sequence or resolve a blocker, edit this guide with the prerequisites, commands that worked, and observations that confirmed readiness. Include operator steps when needed. Recheck transient conditions next session. Before handing setup back, make sure another session can reproduce what worked and pick up any unfinished checks from this file.

## Runtime behavior

Derive an observable completion condition from the user's request. Use the available robot capabilities within the task's operating limits. Check the physical effect of consequential actions. For continuing tasks, put repeated observations or control in a module and wake the owning conversation when it has a decision to make. Record reusable operating choices here as they are verified.

Before repeating an operation you scripted inline, check `inventory` for an RPC that already does it. If one exists, call it. Otherwise, put the working logic in a module under the profile’s `modules/` directory. Expose the inputs that vary between attempts as parameters of an `@rpc` method. Keep the operation’s checks in the method and document its inputs, units where relevant, and possible outcomes in its docstring. Deploy the module and call the RPC on the next attempt.

## Evaluation and improvement

Use evidence from the requested work to report what succeeded, failed, or could not be observed. If the outcome is unresolved, use the first failed or unobserved step to choose a bounded recovery within the task. When improving a reusable policy, use the [evaluation guide](evaluation.md) to design a comparison on this deployment. A live task can supply the first evidence even when there is no simulator or prior dataset.
