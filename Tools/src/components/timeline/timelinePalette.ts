/**
 * Canvas colors read from the design tokens, so the canvas and the CSS chrome never diverge.
 */

/** Colors the canvas needs, by token role. */
export interface TimelinePalette {
  left: string;
  right: string;
  grf: string;
  root: string;
  support: string;
  penetration: string;
  info: string;
  line: string;
  lineStrong: string;
  text: string;
  textMuted: string;
  surface: string;
  surface2: string;
  accent: string;
}

const VAR_NAMES: Record<keyof TimelinePalette, string> = {
  left: "--c-data-left",
  right: "--c-data-right",
  grf: "--c-data-grf",
  root: "--c-data-root",
  support: "--c-data-support",
  penetration: "--c-data-penetration",
  info: "--c-info",
  line: "--c-line",
  lineStrong: "--c-line-strong",
  text: "--c-text",
  textMuted: "--c-text-muted",
  surface: "--c-surface",
  surface2: "--c-surface-2",
  accent: "--c-accent",
};

/** Token values, duplicated only as a guard for environments without a computed style. */
const FALLBACKS: TimelinePalette = {
  left: "#35c4d7",
  right: "#f08a3c",
  grf: "#f5c04a",
  root: "#5b9ff0",
  support: "#a98bf0",
  penetration: "#ef5350",
  info: "#6fa8dc",
  line: "#243040",
  lineStrong: "#33445a",
  text: "#d9e1ec",
  textMuted: "#93a1b5",
  surface: "#111720",
  surface2: "#161e29",
  accent: "#f0b23c",
};

/** Resolve the palette from the document tokens. */
export function readTimelinePalette(): TimelinePalette {
  if (typeof document === "undefined") return { ...FALLBACKS };
  const styles = getComputedStyle(document.documentElement);
  const palette = { ...FALLBACKS };
  for (const key of Object.keys(VAR_NAMES) as Array<keyof TimelinePalette>) {
    const value = styles.getPropertyValue(VAR_NAMES[key]).trim();
    if (value.length > 0) palette[key] = value;
  }
  return palette;
}
