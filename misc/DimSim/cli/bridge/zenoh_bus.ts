/**
 * ZenohBus — the bridge's link to dimos, one zenoh session per channel.
 *
 * Messages keep their LCM encoding (what dimos's ZenohTransport carries) and
 * land on dimos's key layout: "/odom#geometry_msgs.PoseStamped" under base key
 * "dimos/dimsim/abc" is "dimos/dimsim/abc/odom/geometry_msgs.PoseStamped".
 */

import { Config, open, type Publisher, type Session } from "@robotics/zenoh-deno";

/** "/odom#geometry_msgs.PoseStamped" -> "<baseKey>/odom/geometry_msgs.PoseStamped" */
export function channelKey(baseKey: string, channel: string): string {
  const [topic, type] = channel.split("#");
  const name = topic.replace(/^\/+/, "");
  return type ? `${baseKey}/${name}/${type}` : `${baseKey}/${name}`;
}

export class ZenohBus {
  private publishers = new Map<string, Promise<Publisher>>();

  private constructor(private session: Session, readonly baseKey: string) {}

  /** configJson5: a full zenoh config ("" = zenoh's defaults). */
  static async open(configJson5: string, baseKey: string): Promise<ZenohBus> {
    return new ZenohBus(await open(configJson5 ? Config.fromJson5(configJson5) : Config.default()), baseKey);
  }

  /** Publish already LCM-encoded bytes on a "/topic#pkg.Type" channel. */
  async publishRaw(channel: string, data: Uint8Array): Promise<void> {
    const key = channelKey(this.baseKey, channel);
    let publisher = this.publishers.get(key);
    if (!publisher) {
      publisher = this.session.declarePublisher(key);
      this.publishers.set(key, publisher);
    }
    await (await publisher).put(data);
  }

  async publish<T extends { encode(): Uint8Array }>(channel: string, msg: T): Promise<void> {
    await this.publishRaw(channel, msg.encode());
  }

  async subscribe<T>(
    channel: string,
    msgClass: { decode(data: Uint8Array): T },
    handler: (msg: T) => void,
  ): Promise<void> {
    const key = channelKey(this.baseKey, channel);
    await this.session.declareSubscriber(key, {
      handler: (sample) => {
        try {
          handler(msgClass.decode(sample.payload().toBytes()));
        } catch (e) {
          console.error(`[zenoh] bad message on ${key}:`, e);
        }
      },
    });
  }

  async close(): Promise<void> {
    await this.session.close();
  }
}
