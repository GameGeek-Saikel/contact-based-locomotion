/**
 * Contact hysteresis over the lower of the heel and toe probes. The whole foot counts as grounded
 * while the decision height is at or below the world ground plane plus the height tolerance; it
 * leaves only after both probes stay above the exit height for several consecutive samples. In
 * "any" mode the caller may confirm a shallow hover with the lowest visible sole point, so this
 * module only sees the final decision height. Horizontal speed is a slip measurement, never a
 * contact condition. Pure functions over sampled arrays.
 */

/** Thresholds that decide whether one foot counts as grounded. */
export interface ContactJudgeConfig {
  /** Probe height at or below which a sample may enter contact, m. The caller adds foot offsets. */
  enterHeightM: number;
  /** Exit threshold is the entry threshold multiplied by this factor. Never below 1. */
  exitFactor: number;
  /** Consecutive samples required to enter and to leave contact. At least 1. */
  minFrames: number;
}

/** Inclusive sample range of one detected contact. */
export interface ContactRange {
  startIndex: number;
  endIndex: number;
}

/** Contact flags and index ranges for one foot. */
export interface ContactDetection {
  /** 1 while the foot is in contact. */
  flags: Uint8Array;
  ranges: ContactRange[];
}

function exitCondition(height: number | undefined, heightLimit: number): boolean {
  if (height === undefined) return true;
  if (!Number.isFinite(height)) return true;
  return height > heightLimit;
}

/**
 * Detect contact ranges with hysteresis.
 *
 * Entry needs `minFrames` consecutive samples at or below the entry height. Exit needs
 * `minFrames` consecutive samples above the entry height scaled by `exitFactor`. The range ends
 * at the last frame before that confirmed exit run: the transition frames that triggered the exit
 * are not counted as contact time or slip. The flag array is contiguous over each range.
 */
export function judgeFootContact(
  heights: Float32Array,
  config: ContactJudgeConfig,
): ContactDetection {
  const count = heights.length;
  const flags = new Uint8Array(count);
  const ranges: ContactRange[] = [];
  const minFrames = Math.max(1, Math.round(Number.isFinite(config.minFrames) ? config.minFrames : 1));
  const factor = Math.max(1, Number.isFinite(config.exitFactor) ? config.exitFactor : 1);
  const exitHeight = config.enterHeightM * factor;
  const canEnter = new Uint8Array(count);
  for (let index = 0; index < count; index += 1) {
    const height = heights[index];
    const qualifies =
      height !== undefined && Number.isFinite(height) && height <= config.enterHeightM;
    canEnter[index] = qualifies ? 1 : 0;
  }
  let cursor = 0;
  while (cursor < count) {
    if (canEnter[cursor] === 0) {
      cursor += 1;
      continue;
    }
    let qualifiedEnd = cursor;
    while (qualifiedEnd < count && canEnter[qualifiedEnd] === 1) qualifiedEnd += 1;
    if (qualifiedEnd - cursor < minFrames) {
      cursor = qualifiedEnd;
      continue;
    }
    let scan = qualifiedEnd;
    let exitRun = 0;
    let exitStart = -1;
    while (scan < count) {
      if (exitCondition(heights[scan], exitHeight)) {
        if (exitRun === 0) exitStart = scan;
        exitRun += 1;
        if (exitRun >= minFrames) break;
      } else {
        exitRun = 0;
        exitStart = -1;
      }
      scan += 1;
    }
    const endIndex = exitStart >= 0 ? exitStart - 1 : count - 1;
    for (let index = cursor; index <= endIndex; index += 1) flags[index] = 1;
    ranges.push({ startIndex: cursor, endIndex });
    cursor = endIndex + 1;
  }
  return { flags, ranges };
}

/** Per-sample contact summary for both feet. Times use the sample interval `dt`. */
export interface ContactFlagSummary {
  doubleSupportS: number;
  flightS: number;
  /** Fraction of samples with at least one foot in contact. */
  groundedRatio: number;
  leftGroundedS: number;
  rightGroundedS: number;
}

/** Summarize double support, flight, and grounded time from two contact flag arrays. */
export function summarizeContactFlags(
  left: Uint8Array,
  right: Uint8Array,
  dt: number,
): ContactFlagSummary {
  const count = Math.min(left.length, right.length);
  const step = Number.isFinite(dt) && dt > 0 ? dt : 0;
  let doubleSupport = 0;
  let flight = 0;
  let grounded = 0;
  let leftGrounded = 0;
  let rightGrounded = 0;
  for (let index = 0; index < count; index += 1) {
    const leftDown = left[index] === 1;
    const rightDown = right[index] === 1;
    if (leftDown) leftGrounded += 1;
    if (rightDown) rightGrounded += 1;
    if (leftDown && rightDown) doubleSupport += 1;
    else if (!leftDown && !rightDown) flight += 1;
    if (leftDown || rightDown) grounded += 1;
  }
  return {
    doubleSupportS: doubleSupport * step,
    flightS: flight * step,
    groundedRatio: count === 0 ? 0 : grounded / count,
    leftGroundedS: leftGrounded * step,
    rightGroundedS: rightGrounded * step,
  };
}

/** Start index of every maximal run where both feet are grounded. */
export function doubleSupportStarts(left: Uint8Array, right: Uint8Array): number[] {
  const starts: number[] = [];
  const count = Math.min(left.length, right.length);
  for (let index = 0; index < count; index += 1) {
    const active = left[index] === 1 && right[index] === 1;
    if (!active) continue;
    if (index === 0 || left[index - 1] !== 1 || right[index - 1] !== 1) starts.push(index);
  }
  return starts;
}

/** Start index of every maximal run where both feet are airborne. */
export function flightStarts(left: Uint8Array, right: Uint8Array): number[] {
  const starts: number[] = [];
  const count = Math.min(left.length, right.length);
  for (let index = 0; index < count; index += 1) {
    const airborne = left[index] !== 1 && right[index] !== 1;
    if (!airborne) continue;
    if (index === 0 || left[index - 1] === 1 || right[index - 1] === 1) starts.push(index);
  }
  return starts;
}
