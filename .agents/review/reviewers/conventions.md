---
model: luna
effort: medium
---
# Conventions

Compare the change with the practices this repository documents for itself: the
guide for agents below, `CONTRIBUTING.md`, and the documentation next to the
code that changes.

Report where the change departs from them in a way a maintainer would ask to
have fixed: a module, stream or blueprint that does not follow the documented
pattern, a public behaviour changed without its documentation, a new dependency
or configuration key that is not declared where the others are.

Things to check:

- Look for modules by protocol, type or subclass, never a string.
- Use the standard IN/OUT formats; avoid creating pointless abstractions.
- Don't do significant work at import time, modules should import fast.
