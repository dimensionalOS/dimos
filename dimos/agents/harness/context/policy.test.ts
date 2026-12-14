import assert from "node:assert/strict";
import type { AssistantMessage, ImageContent, Message, ToolResultMessage } from "@earendil-works/pi-ai";
import { OLDER_PICTURE, OLDER_PICTURES, evictPictures } from "#dimos/agents/harness/context/policy.ts";
import { fauxAssistantMessage, fauxToolCall } from "@earendil-works/pi-ai";
import { test } from "node:test";

const image = (data: string): ImageContent => ({ type: "image", data, mimeType: "image/jpeg" });

const assistant = (round: number): AssistantMessage =>
  fauxAssistantMessage([fauxToolCall("python", { code: "x" }, { id: `c${round}` })], { timestamp: round });

function cell(round: number): ToolResultMessage {
  return {
    role: "toolResult",
    toolCallId: `c${round}`,
    toolName: "python",
    content: [{ type: "text", text: `round ${round}` }, image(`r${round}a`), image(`r${round}b`)],
    isError: false,
    timestamp: round,
  };
}

/** The opening (three pictures), then `rounds` cells with two pictures each, as a robot-use history grows. */
function history(rounds: number): Message[] {
  const messages: Message[] = [
    {
      role: "user",
      content: [
        { type: "text", text: "# Task" },
        { type: "text", text: "[picture: head]" },
        image("o1"),
        { type: "text", text: "[picture: left]" },
        image("o2"),
        { type: "text", text: "[picture: right]" },
        image("o3"),
      ],
      timestamp: 0,
    },
  ];
  for (let round = 1; round <= rounds; round += 1) messages.push(assistant(round), cell(round));
  return messages;
}

function shown(messages: readonly Message[]): string[] {
  return messages.flatMap((message) =>
    (message.role === "user" || message.role === "toolResult") && typeof message.content !== "string"
      ? message.content.flatMap((block) => (block.type === "image" ? [block.data] : []))
      : [],
  );
}

test("older pictures leave the context in batches", () => {
  const limits = { maxImages: 20, keepImages: 14 };
  // 3 + 2 × 8 = 19 pictures: nothing goes yet.
  assert.equal(shown(evictPictures(history(8), limits)).length, 19);
  // Round 9 makes 21: the opening's three and rounds 1 and 2 go (7), leaving 14.
  const ninth = evictPictures(history(9), limits);
  assert.deepEqual(shown(ninth), [
    "r3a",
    "r3b",
    "r4a",
    "r4b",
    "r5a",
    "r5b",
    "r6a",
    "r6b",
    "r7a",
    "r7b",
    "r8a",
    "r8b",
    "r9a",
    "r9b",
  ]);
  const opening = ninth[0];
  assert.ok(opening?.role === "user" && typeof opening.content !== "string");
  assert.deepEqual(
    opening.content.map((block) => (block.type === "text" ? block.text : block.type)),
    ["# Task", "[picture: head]", OLDER_PICTURE, "[picture: left]", OLDER_PICTURE, "[picture: right]", OLDER_PICTURE],
  );
  const first = ninth[2] as ToolResultMessage;
  assert.deepEqual(first.content, [
    { type: "text", text: "round 1" },
    { type: "text", text: OLDER_PICTURES },
  ]);
  // Rounds 10 to 12 only add (16, 18, 20); the context before them stays as it was, for the provider's cache.
  const twelfth = evictPictures(history(12), limits);
  assert.equal(shown(twelfth).length, 20);
  assert.deepEqual(twelfth.slice(0, ninth.length), ninth);
  // Round 13 makes 22: rounds 3 to 6 go (8), leaving 14.
  assert.deepEqual(shown(evictPictures(history(13), limits)).slice(0, 2), ["r7a", "r7b"]);
  // A request between a round's results and the next answer sees the same pictures.
  const pending = history(9);
  pending.push({ role: "user", content: "Continue.", timestamp: 99 });
  assert.deepEqual(shown(evictPictures(pending, limits)), shown(ninth));
});
