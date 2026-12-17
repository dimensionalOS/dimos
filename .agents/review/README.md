# Review agents

Every pull request from a branch of this repository is reviewed by a set of
agents on the warm GPU runners. `bin/ci/review` runs them and keeps one comment
on the pull request, rewritten as each agent finishes. The review is advisory:
nothing in it blocks a merge.

The review job reads this directory, `bin/ci/review` and `AGENTS.md` from `main`,
never from the pull request. A change here takes effect once it is merged.

## What is here

| File | What it is |
| --- | --- |
| `reviewers/*.md` | One reviewer per file. The first line (`# Title`) names it in the comment, the rest is its brief. All reviewers run at the same time. |
| `rules.md` | What every reviewer is told: how to work in the checkout, what to report and how to rate it. |
| `findings.schema.json` | The form of a reviewer's answer. `bin/ci/review` turns it into the comment. |
| `config.toml` | The model, the time limit per reviewer, the pull request's setup command and extra environment. |

To add a reviewer, add a file to `reviewers/`, named in lower case with hyphens.

## What a reviewer can do

A reviewer is a Codex agent (`codex exec`) started in the pull request's checkout,
merged into its base branch, after the pull request's own `bin/ci/full-env` has
installed and built everything. It can read the code and run it.

Whatever it runs, and `bin/ci/full-env` before it, runs in the runner's sandbox:
the checkout, the home directory and `/tmp` are writable, `.git` is not, the
network works, and there is no credential to find. The sandbox has no GPU and no
display yet, so tests that need one cannot run in a review.

What an agent writes ends up in a public comment and may repeat what the pull
request's author wrote, so `bin/ci/review` strips HTML, links, mentions and issue
references from it.

## Trying a change before it is merged

Jobs only ever run `main`'s copy. To try a branch, on a runner whose agent is
stopped: `ci-agent review-try <pull request number> <branch>`. It reviews that
pull request with the branch's `bin/ci/review` and this directory as the branch
has them, and prints the comment instead of posting it.
