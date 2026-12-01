import { truncateToWidth, visibleWidth } from "@earendil-works/pi-tui";
import { accent } from "#dimos/agents/frontends/tui/style.ts";

/** Scroll just the body to keep the focused line on screen. Pin controls and status to the bottom. */
export function menuPanel(width: number, height: number, body: string[], footer: string[], focus?: number): string[] {
  const reserved = focus === undefined ? 0 : 1;
  const footerHeight = Math.max(0, height - reserved);
  const bottom = footer.slice(Math.max(0, footer.length - footerHeight));
  const space = height - bottom.length;
  const start = Math.max(0, (focus ?? 0) - space + 1);
  const rows = body.slice(start, start + space);
  while (rows.length < space) rows.push("");
  return [...rows, ...bottom].map((row) => truncateToWidth(row, width));
}

/** Keep the selected row centered until either end of the list is visible. */
export function menuList<T>(
  items: readonly T[],
  selected: number,
  height: number,
  label: (item: T) => string,
): string[] {
  const start = Math.max(0, Math.min(selected - Math.floor(height / 2), items.length - height));
  return items
    .slice(start, start + height)
    .map((item, offset) => (start + offset === selected ? accent("› ") : "  ") + label(item));
}

/** Align two terminal columns by their displayed width, including wide and styled characters. */
export function columns(left: string, right: string, leftWidth: number): string {
  const label = truncateToWidth(left, leftWidth);
  return label + " ".repeat(leftWidth - visibleWidth(label)) + " │ " + right;
}
