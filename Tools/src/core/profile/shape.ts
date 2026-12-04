import type { DeliveryShape } from "../../types/profile";
import { clamp } from "../../lib/misc";
import { t } from "../../i18n";

/** Smallest authoring sample count. */
export const MIN_SHAPE_SAMPLES = 1;
/** Largest authoring sample count; the baked grid has `MAX_SHAPE_SAMPLES` intervals. */
export const MAX_SHAPE_SAMPLES = 16;
/** Constant delivery over the window. */
export const DEFAULT_SHAPE: readonly number[] = [1];

/** A fresh constant delivery; safe to mutate. */
export function createShape(): DeliveryShape {
  return [...DEFAULT_SHAPE];
}

/**
 * Scale that makes the positive increments sum to one, or null when the shape cannot deliver.
 *
 * The authored samples are relative: the bake multiplies them by this scale so the row impulse is
 * the gross forward lobe and the last sample is the net share.
 */
export function shapeScale(shape: readonly number[]): number | null {
  let positive = 0;
  let previous = 0;
  for (const value of shape) {
    if (!Number.isFinite(value)) return null;
    const delta = value - previous;
    if (delta > 0) positive += delta;
    previous = value;
  }
  return positive > 1e-9 ? 1 / positive : null;
}

/** Signed cumulative `G(u)`, in [-1, 1]; the authored shape scaled so the forward lobe is one. */
export function shapeCumulative(shape: readonly number[], u: number): number {
  const count = shape.length;
  if (count === 0) return 0;
  const scale = shapeScale(shape);
  if (scale === null) return 0;
  const position = clamp(u, 0, 1) * count;
  const index = Math.min(count - 1, Math.floor(position));
  const fraction = position - index;
  const before = index === 0 ? 0 : (shape[index - 1] ?? 0);
  const after = shape[index] ?? 0;
  return clamp((before + (after - before) * fraction) * scale, -1, 1);
}

/** Signed share delivered over [u0, u1]. */
export function shapeTickShare(shape: readonly number[], u0: number, u1: number): number {
  return shapeCumulative(shape, u1) - shapeCumulative(shape, u0);
}

/** Net share of the row, in (0, 1]. */
export function shapeNetShare(shape: readonly number[]): number {
  const count = shape.length;
  if (count === 0) return 0;
  const scale = shapeScale(shape);
  if (scale === null) return 0;
  return clamp((shape[count - 1] ?? 0) * scale, 0, 1);
}

/** Largest normalized increment over the mean increment: the peak factor of the envelope. */
export function shapePeakFactor(shape: readonly number[]): number {
  const count = shape.length;
  if (count === 0) return 1;
  const scale = shapeScale(shape);
  if (scale === null) return 1;
  let previous = 0;
  let largest = 0;
  for (const value of shape) {
    const delta = (value - previous) * scale;
    if (delta > largest) largest = delta;
    previous = value;
  }
  return largest * count;
}

/** Reverse extent as a share of the gross forward lobe, 0..1. */
export function shapeReverseShare(shape: readonly number[]): number {
  return clamp(1 - shapeNetShare(shape), 0, 1);
}

/** True when the shape carries a reverse lobe. */
export function shapeHasReverseLobe(shape: readonly number[]): boolean {
  let minimum = 0;
  for (const value of shape) minimum = Math.min(minimum, value);
  return minimum < -1e-9;
}

/**
 * Load-time validation of an authored shape.
 *
 * A contact row is a signed cumulative curve in [-1, 1] that ends on a positive sample, so the row
 * has a net push along its authored direction. The curve may rise and then fall: a negative tail is
 * a reverse impulse at the end of the window, which the runtime delivers as a negative share. An
 * external preset carries no reverse lobe, so its samples are non-decreasing.
 */
export function validateShape(shape: readonly number[], external = false): string | null {
  if (!Array.isArray(shape) || shape.length < MIN_SHAPE_SAMPLES || shape.length > MAX_SHAPE_SAMPLES) {
    return t("profile-shape-error-length", { min: MIN_SHAPE_SAMPLES, max: MAX_SHAPE_SAMPLES });
  }
  const low = external ? 0 : -1;
  let previous = 0;
  for (let index = 0; index < shape.length; index += 1) {
    const value = shape[index] ?? Number.NaN;
    if (!Number.isFinite(value) || value < low || value > 1) {
      return t("profile-shape-error-range", { low, sample: index + 1 });
    }
    if (external && value < previous - 1e-9) {
      return t("profile-shape-error-monotonic", { sample: index + 1 });
    }
    previous = value;
  }
  const last = shape[shape.length - 1] ?? 0;
  if (!(last > 0)) return t("profile-shape-error-last");
  return null;
}

/** Copy with every sample rounded to the authoring precision and clamped to the legal range. */
export function normalizeShape(shape: readonly number[]): DeliveryShape {
  return shape.map((value) => (Number.isFinite(value) ? Math.round(clamp(value, -1, 1) * 10000) / 10000 : 0));
}

/** Deep copy of a shape. */
export function copyShape(shape: readonly number[]): DeliveryShape {
  return [...shape];
}
