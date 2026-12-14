import type { EpochMs } from "#dimos/agents/shared/protocol/time.ts";
import type { Command } from "#dimos/agents/cli/commands/base.ts";
import { connect } from "#dimos/agents/sdk/main.ts";
import { newActionRequest } from "#dimos/agents/shared/protocol/actions/request.ts";
import { owner, refusalOfFailure } from "#dimos/agents/sdk/failures.ts";
import { ownedConversation } from "#dimos/agents/cli/commands/run.ts";
import { refusalText } from "#dimos/agents/shared/view-models/outcome.ts";
import { retryByRequestId } from "#dimos/agents/sdk/retry.ts";
import { unixSocket } from "#dimos/agents/sdk/node.ts";

/**
 * `dimos agent abort --conversation ID`: the conversation's live run stops and its queued inputs are withdrawn; 0 once
 * the gateway did so, 1 when it refused. A gateway that is not running has nothing to stop.
 */
export const runAbort: Command = async (options) => {
  const id = options.conversation;
  if (id === null) throw new Error("dimos agent abort needs --conversation ID");
  try {
    const client = await connect(unixSocket({ path: options.paths.socket, label: "abort" }));
    try {
      const owned = await ownedConversation(client, id);
      if (typeof owned === "string") {
        process.stderr.write(`${owned}\n`);
        return 1;
      }
      try {
        const aborted = await retryByRequestId(client, { request: newActionRequest() }, (sameArgs) =>
          owner(owned.conversation).abort(sameArgs),
        );
        if (!aborted.ok) {
          process.stderr.write(`${refusalText(aborted.refusal)}\n`);
          return 1;
        }
        process.stdout.write(`Conversation ${id} aborted.\n`);
        return 0;
      } finally {
        owned.conversation.release();
      }
    } finally {
      await client.close();
    }
  } catch (error) {
    process.stderr.write(`${refusalText(refusalOfFailure(error, Date.now() as EpochMs))}\n`);
    return 1;
  }
};
