/** Small pure helpers shared by the studio. */

/** Clamp `value` into `[min, max]`. Returns `min` when the bounds are inverted. */
export function clamp(value: number, min: number, max: number): number {
  if (!Number.isFinite(value)) return min;
  return Math.min(max, Math.max(min, value));
}

/** Linear interpolation. */
export function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

/** Round to a fixed number of decimals. */
export function roundTo(value: number, digits: number): number {
  const factor = 10 ** digits;
  return Math.round(value * factor) / factor;
}

/** Divide, returning null for a zero or non-finite denominator. */
export function safeDivide(numerator: number, denominator: number): number | null {
  if (!Number.isFinite(numerator) || !Number.isFinite(denominator) || denominator === 0) return null;
  const result = numerator / denominator;
  return Number.isFinite(result) ? result : null;
}

/** True for a finite number. */
export function isFiniteNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

/** Unique id with a stable prefix, for example `state-m3k2`. */
export function createId(prefix: string): string {
  const random = typeof crypto !== "undefined" && "randomUUID" in crypto
    ? crypto.randomUUID().slice(0, 8)
    : Math.random().toString(36).slice(2, 10);
  return `${prefix}-${random}`;
}

/** ISO timestamp for logs and exports. */
export function nowIso(): string {
  return new Date().toISOString();
}

/** Deep clone for plain JSON data. */
export function cloneJson<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T;
}

/** Names accepted as TOML bare keys and by the CBL loaders. */
export const NAME_PATTERN = /^[A-Za-z0-9_-]+$/;

/** True when `name` can be written as a profile table name. */
export function isValidProfileName(name: string): boolean {
  return NAME_PATTERN.test(name) && name.length > 0 && name.length <= 64;
}

/** True when `id` can be used as a quoted animation key. */
export function isValidAnimationId(id: string): boolean {
  return id.length > 0 && id.length <= 128 && !/[\u0000-\u001f"\\]/.test(id);
}

/** Format milliseconds as `123 ms` or `1.24 s`. */
export function formatDurationMs(ms: number): string {
  if (!Number.isFinite(ms)) return "N/A";
  return ms < 1000 ? `${Math.round(ms)} ms` : `${(ms / 1000).toFixed(2)} s`;
}
