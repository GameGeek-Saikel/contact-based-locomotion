/**
 * Estimated ground reaction force from center-of-mass kinematics.
 * F_grf = m * (a_com - g), shown only while a foot is grounded. This is an estimate, not
 * measured force-plate data.
 */

import type { ForceMetrics } from "../../types/analysis";

/** Normal force below which the friction ratio is undefined, N. */
const MIN_NORMAL_FORCE_N = 1e-6;

/** Gravity vector in the Z-up studio world, m/s². */
export function gravityVector(gravityMps2: number): [number, number, number] {
  return [0, 0, -gravityMps2];
}

/** Estimated ground reaction force at one sample: m * (a - g), N. */
export function groundReactionForce(
  acceleration: [number, number, number],
  mass: number,
  gravityMps2: number,
): [number, number, number] {
  return [
    mass * acceleration[0],
    mass * acceleration[1],
    mass * (acceleration[2] + gravityMps2),
  ];
}

/** Required friction coefficient mu = |F_horizontal| / max(N, epsilon), with N the CBL plant load. */
export function requiredFriction(force: [number, number, number], normalLoadN: number): number {
  const horizontal = Math.hypot(force[0], force[1]);
  return horizontal / Math.max(normalLoadN, MIN_NORMAL_FORCE_N);
}

/** GRF and required friction series. Airborne samples carry zero force. */
export interface ForceSeries {
  grf: Float32Array;
  frictionRequired: Float32Array;
}

/**
 * Build the per-sample force series from COM acceleration.
 *
 * `groundedFeet` is the number of loaded feet at the sample. The friction demand uses the CBL
 * contact budget's plant load, `m g / grounded feet` on flat ground, rather than the measured
 * vertical reaction: the studio and the generator then share one denominator, and a
 * double-support sample asks each plant for its half of the body weight.
 */
export function computeForceSeries(
  comAcceleration: Float32Array,
  sampleCount: number,
  mass: number,
  gravityMps2: number,
  grounded: Uint8Array,
  groundedFeet: Uint8Array,
): ForceSeries {
  const grf = new Float32Array(sampleCount * 3);
  const frictionRequired = new Float32Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    if (grounded[index] !== 1) continue;
    const base = index * 3;
    const force = groundReactionForce(
      [comAcceleration[base] ?? 0, comAcceleration[base + 1] ?? 0, comAcceleration[base + 2] ?? 0],
      mass,
      gravityMps2,
    );
    grf[base] = force[0];
    grf[base + 1] = force[1];
    grf[base + 2] = force[2];
    const feet = Math.max(1, groundedFeet[index] ?? 1);
    frictionRequired[index] = requiredFriction(force, (mass * gravityMps2) / feet);
  }
  return { grf, frictionRequired };
}

/** Aggregate the estimated force series. Grounded-only extrema are null without contact. */
export function computeForceMetrics(
  grf: Float32Array,
  frictionRequired: Float32Array,
  grounded: Uint8Array,
  sampleCount: number,
): ForceMetrics {
  let groundedCount = 0;
  let maxVertical = Number.NEGATIVE_INFINITY;
  let verticalTotal = 0;
  let maxResultant = 0;
  let maxFriction = 0;
  let maxFrictionGrounded = 0;
  let frictionTotal = 0;
  for (let index = 0; index < sampleCount; index += 1) {
    const friction = frictionRequired[index] ?? 0;
    frictionTotal += friction;
    if (friction > maxFriction) maxFriction = friction;
    if (grounded[index] !== 1) continue;
    groundedCount += 1;
    const base = index * 3;
    const vertical = grf[base + 2] ?? 0;
    if (vertical > maxVertical) maxVertical = vertical;
    verticalTotal += vertical;
    const resultant = Math.hypot(grf[base] ?? 0, grf[base + 1] ?? 0, vertical);
    if (resultant > maxResultant) maxResultant = resultant;
    if (friction > maxFrictionGrounded) maxFrictionGrounded = friction;
  }
  if (groundedCount === 0) {
    return {
      maxVerticalGrfN: null,
      meanVerticalGrfN: null,
      maxResultantGrfN: null,
      maxFrictionRequired: null,
      meanFrictionRequired: null,
      maxFrictionRequiredGrounded: null,
    };
  }
  return {
    maxVerticalGrfN: Number.isFinite(maxVertical) ? maxVertical : null,
    meanVerticalGrfN: verticalTotal / groundedCount,
    maxResultantGrfN: maxResultant,
    maxFrictionRequired: maxFriction,
    meanFrictionRequired: sampleCount === 0 ? null : frictionTotal / sampleCount,
    maxFrictionRequiredGrounded: maxFrictionGrounded,
  };
}
