/**
 * ZenohBus — the bridge's link to dimos, one zenoh session per channel.
 *
 * Messages keep their LCM encoding (what dimos's ZenohTransport carries) and
 * land on dimos's key layout: "/odom#geometry_msgs.PoseStamped" under base key
 * "dimos/dimsim/abc" is "dimos/dimsim/abc/odom/geometry_msgs.PoseStamped".
 */

import { Config, open, type Publisher, type Session } from "@robotics/zenoh-deno";

// The settings dimos hands its native modules (ZenohConfig.to_wire()), as zenoh config paths.
const ZENOH_KEYS: Record<string, string> = {
  mode: "mode",
  connect: "connect/endpoints",
  listen: "listen/endpoints",
  multicast: "scouting/multicast/enabled",
  scout_addr: "scouting/multicast/address",
  interface: "scouting/multicast/interface",
  gossip: "scouting/gossip/enabled",
  connect_timeout_ms: "connect/timeout_ms",
};
const DEFAULTED_WHEN_EMPTY = new Set(["connect", "listen", "scout_addr", "connect_timeout_ms"]);

function zenohConfig(settings: Record<string, unknown>): Config {
  const config = Config.default();
  for (const [name, value] of Object.entries(settings)) {
    const path = ZENOH_KEYS[name];
    if (!path) throw new Error(`unknown zenoh setting: ${name}`);
    const empty = !value || (Array.isArray(value) && value.length === 0);
    if (empty && DEFAULTED_WHEN_EMPTY.has(name)) continue;
    config.insertJson5(path, JSON.stringify(value));
  }
  return config;
}

/** "/odom#geometry_msgs.PoseStamped" -> "<baseKey>/odom/geometry_msgs.PoseStamped" */
export function channelKey(baseKey: string, channel: string): string {
  const [topic, type] = channel.split("#");
  const name = topic.replace(/^\/+/, "");
  return type ? `${baseKey}/${name}/${type}` : `${baseKey}/${name}`;
}

export class ZenohBus {
  private publishers = new Map<string, Promise<Publisher>>();

  private constructor(private session: Session, readonly baseKey: string) {}

  /** settings: dimos's zenoh wire settings ({} = zenoh's defaults). */
  static async open(settings: Record<string, unknown>, baseKey: string): Promise<ZenohBus> {
    return new ZenohBus(await open(zenohConfig(settings)), baseKey);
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
