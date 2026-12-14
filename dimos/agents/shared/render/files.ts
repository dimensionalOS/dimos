import type { FileRef } from "#dimos/agents/shared/protocol/media.ts";
import type { ImageContent } from "@earendil-works/pi-ai";
import { modelImage } from "#dimos/agents/shared/render/lib/model-image.ts";
import { createHash } from "node:crypto";
import { readFile } from "node:fs/promises";

/** The file's bytes, refused when they no longer hash to what was rendered, so a view never shows a changed file as the original. */
export async function readVerified(ref: FileRef): Promise<Buffer> {
  const bytes = await readFile(ref.path);
  const sha256 = createHash("sha256").update(bytes).digest("hex");
  if (sha256 !== ref.sha256) throw new Error(`${ref.path} changed since it was rendered`);
  return bytes;
}

/** An image file as the model receives it; throws when it is not an image sharp can read. */
export async function imageFileContent(path: string): Promise<ImageContent> {
  return (await modelImage(await readFile(path))).content;
}
