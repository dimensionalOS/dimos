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
| `reviewers/*.md` | One reviewer per file. The first line (`# Title`) names it in the comment, the rest is its brief. It can start with a model and effort of its own, as below. All reviewers run at the same time. |
| `rules.md` | What every reviewer is told: how to work in the checkout, what to report and how to rate it. |
| `findings.schema.json` | The form of a reviewer's answer. `bin/ci/review` turns it into the comment. |
| `config.toml` | The default model and effort, the time limit per reviewer, the pull request's setup command, the devices its tests need and extra environment. |

To add a reviewer, add a file to `reviewers/`, named in lower case with hyphens.

A reviewer uses the model and reasoning effort of `config.toml` unless its file
starts with its own, between two `---` lines. Either line can be left out:

```markdown
---
model: sol
effort: high
---
# Correctness

Look for bugs in the changed code ...
```

`model` is one of:

- a family, by its name alone: `astra`, `sol`, `terra` or `luna` today. The
  review uses the model of that family with the highest version
  (`gpt-<version>-<family>`) among those Codex lists for the runners' account
  when it starts: `gpt-6.2-sol` for `sol` at the time of writing. The job log
  names it. If Codex lists none, that reviewer fails and the others review.
- a model's exact name, as `codex exec -m` takes it. It is used until OpenAI
  retires it and has to be changed here then.
- nothing, here and in `config.toml`: Codex uses the model OpenAI recommends at
  the time.

[OpenAI's list](https://learn.chatgpt.com/docs/models) has the current models. A
new one can need a newer Codex on the runners.

`effort` is `low`, `medium`, `high`, `xhigh` or `max`, as far as the model and
the runners' account offer it. With none set, the model's own default applies.
`ultra` gains nothing here: it hands work to further agents, which the runners
turn off.

## What a reviewer can do

A reviewer is a Codex agent (`codex exec`) started in the pull request's checkout,
merged into its base branch, after the pull request's own `bin/ci/full-env` has
installed and built everything. It can read the code and run it.

Whatever it runs, and `bin/ci/full-env` before it, runs in the runner's sandbox:
the checkout, the home directory and `/tmp` are writable, `.git` is not, the
network works, and there is no credential to find. It has the runner's GPU and
its X display, with the `DISPLAY` that `config.toml` sets, so tests that need
them can run in a review.

What an agent writes ends up in a public comment and may repeat what the pull
request's author wrote, so `bin/ci/review` strips HTML, links, mentions and issue
references from it.

## Trying a change before it is merged

Jobs only ever run `main`'s copy. To try a branch, on a runner whose agent is
stopped: `ci-agent review-try <pull request number> <branch>`. It reviews that
pull request with the branch's `bin/ci/review` and this directory as the branch
has them, and prints the comment instead of posting it.
