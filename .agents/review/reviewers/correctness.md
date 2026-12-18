# Correctness

Look for bugs in the changed code: wrong logic, unhandled cases, broken error
paths, races between threads or processes, resources that are not released, and
callers elsewhere in the repository that the change breaks.

Read each changed function together with the code that calls it. Where you
suspect a bug, try to show it: a failing test or a few lines of Python that
trigger it are stronger than an argument.
