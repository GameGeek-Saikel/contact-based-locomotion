import { t } from "../i18n";

/** Display formatting. Every numeric readout in the UI goes through here. */

/** Placeholder for a value that cannot be trusted. */
export const NOT_AVAILABLE = "N/A";

/** Format a number with fixed decimals, without grouping. */
export function formatNumber(value: number | null | undefined, digits = 2): string {
  if (value === null || value === undefined || !Number.isFinite(value)) return NOT_AVAILABLE;
  return value.toFixed(digits);
}

/** Format a value with its unit, for example `1.50 m/s`. */
export function formatUnit(
  value: number | null | undefined,
  unit: string,
  digits = 2,
): string {
  if (value === null || value === undefined || !Number.isFinite(value)) return NOT_AVAILABLE;
  return unit.length > 0 ? `${value.toFixed(digits)} ${unit}` : value.toFixed(digits);
}

/** Format a ratio between 0 and 1 as a percentage. */
export function formatPercent(ratio: number | null | undefined, digits = 1): string {
  if (ratio === null || ratio === undefined || !Number.isFinite(ratio)) return NOT_AVAILABLE;
  return `${(ratio * 100).toFixed(digits)}%`;
}

/** Format seconds as a plain seconds string. */
export function formatSeconds(value: number | null | undefined, digits = 3): string {
  return formatUnit(value, "s", digits);
}

/** Format a timecode as `mm:ss:ff`. */
export function formatTimecode(seconds: number, frameRate: number): string {
  const safe = Number.isFinite(seconds) && seconds >= 0 ? seconds : 0;
  const totalFrames = Math.round(safe * frameRate);
  const frames = totalFrames % Math.round(frameRate);
  const totalSeconds = Math.floor(totalFrames / Math.round(frameRate));
  const secs = totalSeconds % 60;
  const minutes = Math.floor(totalSeconds / 60);
  const pad = (value: number, width: number): string => String(value).padStart(width, "0");
  return `${pad(minutes, 2)}:${pad(secs, 2)}:${pad(frames, 2)}`;
}

/** Format a millisecond duration as seconds with three decimals. */
export function formatMillis(ms: number | null | undefined): string {
  if (ms === null || ms === undefined || !Number.isFinite(ms)) return NOT_AVAILABLE;
  return `${(ms / 1000).toFixed(2)} s`;
}

/** Format a signed value with an explicit plus sign. */
export function formatSigned(value: number | null | undefined, unit: string, digits = 3): string {
  if (value === null || value === undefined || !Number.isFinite(value)) return NOT_AVAILABLE;
  const sign = value > 0 ? "+" : "";
  return `${sign}${value.toFixed(digits)} ${unit}`;
}

/** Format a byte count. */
export function formatBytes(bytes: number): string {
  if (!Number.isFinite(bytes) || bytes < 0) return NOT_AVAILABLE;
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(1)} KB`;
  return `${(bytes / (1024 * 1024)).toFixed(1)} MB`;
}

/** Format a frequency as Hz. */
export function formatHz(value: number | null | undefined, digits = 2): string {
  return formatUnit(value, "Hz", digits);
}

/** Format steps per minute. */
export function formatSpm(value: number | null | undefined, digits = 1): string {
  return formatUnit(value, t("lib-unit-steps-per-minute"), digits);
}

/** Drop trailing zeros from a fixed decimal string: `1.500` -> `1.5`, `30.0` -> `30.0`. */
export function trimDecimal(text: string): string {
  if (!text.includes(".")) return text;
  const [whole, fraction] = text.split(".") as [string, string];
  const trimmed = fraction.replace(/0+$/, "");
  return trimmed.length > 0 ? `${whole}.${trimmed}` : `${whole}.0`;
}
