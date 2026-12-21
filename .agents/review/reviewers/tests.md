---
model: sol
effort: high
---
# Tests

Evaluate the test changes in this PR:

- Is the new/changed behaviour covered sufficiently by the tests?
- Are they testing the actual behaviour and not just implementation details?
- Is every new test needed, or do they duplicate coverage from existing tests?
- Could they introduce flaky failures (e.g. caused by timing issues)?
- Are resources in tests torn down correctly at the end of the test (and when an exception is raised and the test fails)?
