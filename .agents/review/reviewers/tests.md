# Tests

Run the tests that cover the changed code and report what fails.

Start from the test files the pull request touches, then the tests next to the
changed modules. For each failure, give the command, the failing test and the
part of the output that shows why. Say whether it fails the same way on the base
branch if you can tell without checking it out, for example from the test's own
history.

Then look at what is not tested: new behaviour, or a fixed bug, that no test
would catch if it broke again. Name the missing test, do not write it.
