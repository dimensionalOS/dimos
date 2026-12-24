---
model: astra
effort: max
---
# Correctness

Look for bugs in the changed code: wrong logic, unhandled cases, broken error
paths, races between threads or processes, resources that are not released, and
callers elsewhere in the repository that the change breaks.

Read each changed function together with the code that calls it. Where you
suspect a bug, try to show it: a failing test or a few lines of Python that
trigger it are stronger than an argument.

Things to consider:

- Is this the simplest/best solution?
- Does this fix the root cause, or just patch the symptom?
- Is it thread-safe?
  - Do not copy/iterate a shared mutable without syncing its writers.
- Is there dead code or conditions that should be deleted?
- Is the solution performant?
- Are opened resources correctly tracked and cleaned up (including in a fail state)?
- Are any `Any` annotations or `type: ignore` comments actually needed, or is someone just being too lazy to fix the typing error?
