import assert from "node:assert/strict";
import { join } from "node:path";
import { mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { runFacts } from "#dimos/agents/harness/context/runs.ts";
import { spawnSync } from "node:child_process";
import { test } from "node:test";
import { tmpdir } from "node:os";

function runFile(dir: string, runId: string, pid: number | undefined, pidIdentity?: string): void {
  const entry = { run_id: runId, pid, blueprint: "unitree-go2", pid_identity: pidIdentity };
  writeFileSync(join(dir, `${runId}.json`), JSON.stringify(entry));
}

test("only a run whose process is up is a fact", async () => {
  const dir = mkdtempSync(join(tmpdir(), "dimos-run-facts-"));
  try {
    runFile(dir, "up", process.pid);
    runFile(dir, "exited", spawnSync("true").pid);
    writeFileSync(join(dir, "half-written.json"), "{");
    // Off Linux the identity cannot be read, and the pid alone decides.
    if (process.platform === "linux") {
      runFile(dir, "pid-went-to-another-process", process.pid, "00000000-0000-0000-0000-000000000000:1");
    }
    assert.deepEqual(await runFacts(dir), {
      "run:up": { section: "Environment", line: "Run up (blueprint unitree-go2)" },
    });
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
});
