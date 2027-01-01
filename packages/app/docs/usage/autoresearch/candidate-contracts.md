# Candidate contracts and interrupted attempts

## Check the submitted behavior

A session snapshots each submission and verifies its digest when reading it.
For a behavior with several files, use `dimos.autoresearch.artifact.pack_candidate`.
The installed runtime calls `open_candidate` with its runtime ID and expected contract bytes
before loading the entrypoint. The owner defines the contract, including units, frames,
observation order and action semantics. The reader checks the payload hashes and declared
Python dependencies. Use trusted submissions. This check provides neither isolation nor
hardware qualification.

## Resume an interrupted trial

`dimos autoresearch status SESSION` lists unresolved attempts. Each attempt has its own
directory and receipt. After verifying that execution stopped and the environment was reset,
record how that was established.

```sh no-result
dimos autoresearch recover SESSION CANDIDATE ATTEMPT_DIRECTORY --evidence "Stop and reset record"
```

This command records the evidence. The executor owns the stop and reset.
Rerun the original command to continue from the first unfinished index. A measured
failure already has a score and takes no recovery step.

## Compare a frozen pair

Follow the [threshold example](/packages/app/docs/usage/autoresearch/index.md). Replace its last command with
`dimos autoresearch freeze research 2 --reference 1`. Both submissions must have
completed development. Both now run on the reserved cases. The final score belongs
to candidate 2. An experiment that exports the pair must supply a `comparison.json`
with its decision (`accept` to export), `reference`, `selected` and `candidate_sha256`
mapping each candidate number to the digest of its submitted bytes.

## Account for work

`Session.training` records a fit separately from evaluation attempts. The receipt binds
the parent, inputs, command and checkpoint. The session charges elapsed time on both
success and failure. CPU accounting includes reaped local POSIX children. It cannot
measure remote compute or GPU time. CPU limits are checked between operations.
