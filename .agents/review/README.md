# Review agents

Every pull request from a branch of this repository is reviewed by a set of
agents on the GPU runners. `bin/ci/review` runs them and keeps one comment
on the pull request, rewritten as each agent finishes.

## What is here

| File | What it is |
| --- | --- |
| `reviewers/*.md` | One reviewer per file. The first line (`# Title`) names it in the comment, the rest is its brief. It can start with a model, effort and context of its own, as below. All reviewers run at the same time. |
| `rules.md` | What every reviewer is told: how to work in the checkout, what to report and how to rate it. |
| `findings.schema.json` | The form of a reviewer's answer. `bin/ci/review` turns it into the comment. |
| `config.toml` | The default model, effort and context, the time limit per reviewer, the pull request's setup command, the devices its tests need and extra environment. |

To add a reviewer, add a file to `reviewers/`, named in lower case with hyphens.

A reviewer uses the model, reasoning effort and context of `config.toml` unless
its file starts with its own, between two `---` lines. Any line can be left out:

```markdown
---
model: sol
effort: high
context: 500000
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

`context` is the context window in tokens. Codex caps it at the most the model
allows. With none set, Codex's own default for the model applies.
