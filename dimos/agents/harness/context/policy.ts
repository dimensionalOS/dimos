import type { Extension, Harness } from "@earendil-works/pi-durable";
import type { ImageContent, Message, TextContent } from "@earendil-works/pi-ai";
import type { ContextPolicy } from "#dimos/agents/shared/protocol/profiles.ts";
import { GenerationTask, ToolTask, defineExtension, hook } from "@earendil-works/pi-durable";
import { boundProfile } from "#dimos/agents/harness/profiles/context.ts";

type PicturePolicy = NonNullable<ContextPolicy["pictures"]>;

export const OLDER_PICTURE = "[older picture removed to save context]";

export const OLDER_PICTURES = "[older pictures removed to save context]";

/** Pictures that leave together: one user image, or all of one tool result's. */
type Unit = { readonly message: number; readonly block: number | null; readonly count: number };

/** A tool result's content with its pictures gone and a line saying so. */
function withoutPictures(content: readonly (TextContent | ImageContent)[]): (TextContent | ImageContent)[] {
  return [...content.filter((block) => block.type === "text"), { type: "text", text: OLDER_PICTURES }];
}

/**
 * The messages with older pictures replaced by notes, as if they had been removed at the end of each round of tool
 * results: when a round brings the context past `maxImages`, the oldest pictures go until `keepImages` remain. A user
 * image goes alone; a tool result's pictures go together. Replaying from the start each request gives the same prefix
 * until the next batch, so the provider's cache holds between batches.
 */
export function evictPictures(messages: readonly Message[], policy: PicturePolicy): Message[] {
  const units: Unit[] = [];
  const dropped: Unit[] = [];
  let live = 0;
  messages.forEach((message, index) => {
    if (message.role === "user" && typeof message.content !== "string") {
      message.content.forEach((block, position) => {
        if (block.type !== "image") return;
        units.push({ message: index, block: position, count: 1 });
        live += 1;
      });
    } else if (message.role === "toolResult") {
      const count = message.content.filter((block) => block.type === "image").length;
      if (count > 0) {
        units.push({ message: index, block: null, count });
        live += count;
      }
      if (messages[index + 1]?.role !== "toolResult" && live > policy.maxImages) {
        while (live > policy.keepImages && units.length > 0) {
          const unit = units.shift() as Unit;
          dropped.push(unit);
          live -= unit.count;
        }
      }
    }
  });
  if (dropped.length === 0) return [...messages];
  const out = [...messages];
  for (const unit of dropped) {
    const message = out[unit.message];
    if (message === undefined) continue;
    if (message.role === "toolResult") {
      out[unit.message] = { ...message, content: withoutPictures(message.content) };
    } else if (message.role === "user" && typeof message.content !== "string" && unit.block !== null) {
      const content = [...message.content];
      content[unit.block] = { type: "text", text: OLDER_PICTURE };
      out[unit.message] = { ...message, content };
    }
  }
  return out;
}

/**
 * Applies the context policy of each conversation's profile: older pictures leave the request's messages, and a tool
 * round that reaches the reply limit ends the run (every call of the round terminates it).
 */
export function contextPolicyExtension(harness: Pick<Harness, "conversation">): Extension {
  return defineExtension({
    name: "dimos-context-policy",
    hooks: [
      hook(GenerationTask, {
        beforeRequest: async (request, api, context) => {
          const pictures = (await boundProfile(api, api.conversationId, context)).profile.contextPolicy?.pictures;
          return pictures === undefined ? undefined : { messages: evictPictures(request.messages, pictures) };
        },
      }),
      hook(ToolTask, {
        afterTool: async (call, result, api, context) => {
          if (call.parent !== undefined) return undefined;
          const maxReplies = (await boundProfile(api, api.conversationId, context)).profile.contextPolicy?.maxReplies;
          if (maxReplies === undefined) return undefined;
          const conversation = await harness.conversation(api.conversationId, context);
          if (conversation === undefined) return undefined;
          const view = await conversation.context(context);
          const replies = view.messages.filter((message) => message.role === "assistant").length;
          return replies < maxReplies ? undefined : { ...result, control: { ...result.control, terminate: true } };
        },
      }),
    ],
  });
}
