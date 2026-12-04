/** Summary statistics over plain arrays. Every helper is pure and deterministic. */

/** Finite values of an array, in input order. NaN and infinities are skipped. */
export function finiteValues(values: ArrayLike<number>): number[] {
  const result: number[] = [];
  for (let index = 0; index < values.length; index += 1) {
    const value = values[index];
    if (value !== undefined && Number.isFinite(value)) result.push(value);
  }
  return result;
}

/** Arithmetic mean of the finite values, or null when there are none. */
export function mean(values: ArrayLike<number>): number | null {
  const finite = finiteValues(values);
  if (finite.length === 0) return null;
  let sum = 0;
  for (const value of finite) sum += value;
  return sum / finite.length;
}

/** Sum of the finite values. */
export function sum(values: ArrayLike<number>): number {
  let total = 0;
  for (const value of finiteValues(values)) total += value;
  return total;
}

/** Smallest finite value, or null when there are none. */
export function minValue(values: ArrayLike<number>): number | null {
  const finite = finiteValues(values);
  if (finite.length === 0) return null;
  let result = finite[0] as number;
  for (const value of finite) if (value < result) result = value;
  return result;
}

/** Largest finite value, or null when there are none. */
export function maxValue(values: ArrayLike<number>): number | null {
  const finite = finiteValues(values);
  if (finite.length === 0) return null;
  let result = finite[0] as number;
  for (const value of finite) if (value > result) result = value;
  return result;
}

/**
 * Percentile with linear interpolation between order statistics. `q` is 0..100.
 * Returns null for an empty or invalid input.
 */
export function percentile(values: ArrayLike<number>, q: number): number | null {
  const finite = finiteValues(values);
  if (finite.length === 0 || !Number.isFinite(q)) return null;
  const clamped = Math.min(100, Math.max(0, q));
  finite.sort((a, b) => a - b);
  if (finite.length === 1) return finite[0] as number;
  const position = (clamped / 100) * (finite.length - 1);
  const lower = Math.floor(position);
  const upper = Math.min(finite.length - 1, lower + 1);
  const fraction = position - lower;
  const first = finite[lower] as number;
  const second = finite[upper] as number;
  return first + (second - first) * fraction;
}

/** Median value, or null when there are no finite values. */
export function median(values: ArrayLike<number>): number | null {
  return percentile(values, 50);
}

/** True when at least one finite value exists. */
export function hasFinite(values: ArrayLike<number>): boolean {
  for (let index = 0; index < values.length; index += 1) {
    const value = values[index];
    if (value !== undefined && Number.isFinite(value)) return true;
  }
  return false;
}

/** Clamp a value into a range, swapping inverted bounds. */
export function clampRange(value: number, min: number, max: number): number {
  const low = Math.min(min, max);
  const high = Math.max(min, max);
  return Math.min(high, Math.max(low, value));
}
