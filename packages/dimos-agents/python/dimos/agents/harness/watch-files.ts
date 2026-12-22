import { unwatchFile, watchFile } from "node:fs";

/** Re-scan when any observed path changes, including creation, removal and atomic replacement. */
export async function watchFiles(
  scan: (observe: (path: string) => void, active: () => boolean) => void | Promise<void>,
  report: (error: unknown) => void,
): Promise<() => void> {
  const watched = new Set<string>();
  let closed = false;
  let refreshing = false;
  let dirty = false;

  function changed(): void {
    refresh().catch(report);
  }

  async function refresh(): Promise<void> {
    dirty = true;
    if (refreshing) return;
    refreshing = true;
    try {
      while (dirty && !closed) {
        dirty = false;
        const seen = new Set<string>();
        await scan(
          (path) => {
            seen.add(path);
            if (closed || watched.has(path)) return;
            watchFile(path, { interval: 500, persistent: false }, changed);
            watched.add(path);
          },
          () => !closed,
        );
        for (const path of watched) {
          if (seen.has(path)) continue;
          unwatchFile(path, changed);
          watched.delete(path);
        }
      }
    } finally {
      refreshing = false;
    }
  }

  function close(): void {
    closed = true;
    for (const path of watched) unwatchFile(path, changed);
    watched.clear();
  }

  try {
    await refresh();
    return close;
  } catch (error) {
    close();
    throw error;
  }
}
