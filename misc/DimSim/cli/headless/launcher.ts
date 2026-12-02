/**
 * Headless Launcher — Playwright-based headless Chromium for CI/CD evals.
 *
 * Rendering modes:
 *   gpu  — Metal/ANGLE (macOS, fast, max ~3 parallel pages)
 *   cpu  — SwiftShader (Linux CI, no GPU needed, sequential only on <16 cores)
 */

import { chromium, type Browser, type Page } from "playwright";

export type RenderMode = "gpu" | "cpu";

export interface LaunchOptions {
  url: string;
  timeout?: number;
  render?: RenderMode;
}

export interface HeadlessInstance {
  browser: Browser;
  page: Page;
  close: () => Promise<void>;
}

export interface MultiPageInstance {
  browser: Browser;
  pages: Page[];
  channels: string[];
  close: () => Promise<void>;
}

export interface MultiPageOptions {
  url: string;
  numPages: number;
  timeout?: number;
  render?: RenderMode;
}

// ── Chrome flags per render mode ──────────────────────────────────────────

function _hasDisplay(): boolean {
  return Boolean(Deno.env.get("DISPLAY") || Deno.env.get("WAYLAND_DISPLAY"));
}

const GPU_ARGS = [
  "--headless=new",
  "--no-sandbox",
  "--disable-setuid-sandbox",
  "--disable-features=SkiaGraphite",
  "--enable-webgl",
  "--enable-webgl2",
  "--ignore-gpu-blocklist",
  "--enable-gpu",
  "--use-gl=angle",
  // Metal is macOS-only. With no display (ssh, services), Linux's default GPU path crashes, so use EGL with no window system.
  ...(Deno.build.os === "darwin" ? ["--use-angle=metal"] : _hasDisplay() ? [] : ["--use-angle=gl-egl", "--ozone-platform=headless"]),
  "--in-process-gpu",
  "--disable-gpu-sandbox",
  // Prevent Chrome from throttling timers in headless/background mode
  "--disable-background-timer-throttling",
  "--disable-backgrounding-occluded-windows",
  "--disable-renderer-backgrounding",
];

const CPU_ARGS = [
  "--headless=new",
  "--no-sandbox",
  "--disable-setuid-sandbox",
  "--disable-features=SkiaGraphite",
  "--enable-webgl",
  "--enable-webgl2",
  "--use-gl=angle",
  "--use-angle=swiftshader",
  "--enable-unsafe-swiftshader",
  "--disable-gpu",
  // Prevent Chrome from throttling timers in headless/background mode
  "--disable-background-timer-throttling",
  "--disable-backgrounding-occluded-windows",
  "--disable-renderer-backgrounding",
];

// Default: bundled Chromium (works on Linux + macOS in CPU mode with SwiftShader).
// Set DIMSIM_CHROME_CHANNEL=chrome to use system Google Chrome (needed for hardware
// WebGL on macOS — bundled Chromium ships without the full Metal/ANGLE GPU stack).
const LAUNCH_CHANNEL = Deno.env.get("DIMSIM_CHROME_CHANNEL") || undefined;

// ── Helpers ───────────────────────────────────────────────────────────────

/** Filter noisy browser console output — only forward errors, warnings, and eval/bridge logs. */
function hookPageConsole(page: Page, tag: string): void {
  const verbose = Deno.env.get("DIMSIM_VERBOSE") === "1";
  page.on("console", (msg) => {
    const type = msg.type();
    const text = msg.text();
    if (!verbose) {
      if (text.includes("Texture marked for update") || text.includes("Failed to load resource") ||
          text.includes("GPU stall due to ReadPixels") || text.includes("Automatic fallback to software WebGL") ||
          text.includes("GroupMarkerNotSet")) return;
    }
    if (type === "error") console.error(`${tag} ${text}`);
    else if (type === "warning") console.warn(`${tag} ${text}`);
    else if (verbose || text.startsWith("[eval]") || text.startsWith("[DimosBridge]")) {
      console.log(`${tag} ${text}`);
    }
  });
}

function getViewport(render: RenderMode) {
  // CPU mode: tiny viewport — SwiftShader renders every pixel on CPU
  return render === "cpu"
    ? { width: 320, height: 240 }
    : { width: 1280, height: 720 };
}

export class BrowserLifecycle {
  // Include pending launches so a signal during browser startup also closes Chromium.
  private browsers = new Set<Promise<Browser>>();

  async close(): Promise<void> {
    await Promise.all([...this.browsers].map(async (pending) => {
      const browser = await pending;
      await browser.close();
    }));
  }

  async launch(render: RenderMode): Promise<Browser> {
    const pending = chromium.launch({
      headless: false, // --headless=new is passed via args
      channel: LAUNCH_CHANNEL,
      args: render === "gpu" ? GPU_ARGS : CPU_ARGS,
      // The CLI owns shutdown: Playwright's SIGTERM handler closes Chromium
      // but leaves the bridge server (and thus the Deno process) alive.
      handleSIGTERM: false,
      handleSIGINT: false,
    });
    this.browsers.add(pending);
    try {
      const browser = await pending;
      browser.on("disconnected", () => this.browsers.delete(pending));
      return browser;
    } catch (error) {
      this.browsers.delete(pending);
      throw error;
    }
  }
}

// ── Single-page launcher ─────────────────────────────────────────────────

/** Call before goto; `wait()` resolves once the page calls window.__dimosOnReady (set up, control socket open). */
async function _pageReady(page: Page, timeout: number): Promise<{ wait: () => Promise<void> }> {
  const { promise, resolve } = Promise.withResolvers<void>();
  await page.exposeFunction("__dimosOnReady", () => resolve());
  return { wait: () => _withTimeout(promise, timeout, "page did not report ready") };
}

function _withTimeout<T>(promise: Promise<T>, ms: number, what: string): Promise<T> {
  let timer: ReturnType<typeof setTimeout> | undefined;
  const expired = new Promise<never>((_, reject) => { timer = setTimeout(() => reject(new Error(`${what} within ${ms} ms`)), ms); });
  return Promise.race([promise, expired]).finally(() => clearTimeout(timer));
}

export async function launchHeadless(lifecycle: BrowserLifecycle, options: LaunchOptions): Promise<HeadlessInstance> {
  const { url, timeout = 30000, render = "cpu" } = options;

  console.log(`[headless] Launching: render=${render}`);

  const browser = await lifecycle.launch(render);

  const context = await browser.newContext({ viewport: getViewport(render), deviceScaleFactor: 1 });
  const page = await context.newPage();
  hookPageConsole(page, "[browser]");

  // Default timeout for Playwright calls on this page.
  context.setDefaultTimeout(timeout);
  page.setDefaultTimeout(timeout);

  const ready = await _pageReady(page, timeout);
  await page.goto(url, { waitUntil: "load", timeout });
  await ready.wait();

  console.log("[headless] Engine ready.");

  return {
    browser,
    page,
    close: async () => {
      await browser.close();
      console.log("[headless] Browser closed.");
    },
  };
}

// ── Multi-page launcher (single browser, N tabs) ────────────────────────

export async function launchMultiPage(lifecycle: BrowserLifecycle, options: MultiPageOptions): Promise<MultiPageInstance> {
  const { url, numPages, timeout = 120_000, render = "cpu" } = options;
  const viewport = getViewport(render);

  console.log(`[headless] Multi-page: ${numPages} pages, render=${render}, timeout=${timeout}ms`);

  const browser = await lifecycle.launch(render);

  const pages: Page[] = [];
  const channels: string[] = [];

  for (let i = 0; i < numPages; i++) {
    const channel = `page-${i}`;
    channels.push(channel);

    const context = await browser.newContext({ viewport, deviceScaleFactor: 1 });
    context.setDefaultTimeout(timeout);
    const page = await context.newPage();
    page.setDefaultTimeout(timeout);
    hookPageConsole(page, `[page-${i}]`);

    const pageUrl = `${url}?channel=${channel}`;
    console.log(`[headless] Page ${i}: loading...`);
    const ready = await _pageReady(page, timeout);
    await page.goto(pageUrl, { waitUntil: "load", timeout });
    await ready.wait();
    console.log(`[headless] Page ${i}: ready`);

    pages.push(page);

    // Pages load one at a time: the next starts once this one is fully ready, avoiding GPU/CPU contention.
  }

  console.log(`[headless] All ${numPages} pages ready.`);

  return {
    browser,
    pages,
    channels,
    close: async () => {
      await browser.close();
      console.log("[headless] Browser closed.");
    },
  };
}
