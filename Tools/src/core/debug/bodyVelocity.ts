import type { Vec3 } from "../../types/common";

/** Arrow body length per meter per second of body speed, m/(m/s). */
export const BODY_VELOCITY_METERS_PER_MPS = 0.16;

/** Speeds below this are treated as standing still; m/s. */
export const MIN_BODY_VELOCITY_MPS = 0.02;

/** One resolved body-velocity arrow. */
export interface BodyVelocityVector {
  /** Model center (root bone) at the current time, analyzed world space, m. */
  origin: Vec3;
  /** Unit direction in world XY. */
  direction: Vec3;
  /** Horizontal body speed, m/s. */
  speedMps: number;
  /** Arrow body length, m. */
  bodyLengthM: number;
}

/**
 * Resolve the body velocity arrow from an already sampled horizontal velocity.
 *
 * The velocity comes from the CBL replay track, so it is the replay's body speed and stays nonzero
 * while playback is paused. The arrow is anchored at the root bone, the same model center the
 * drive acts at and the model-direction axes use.
 */
export function computeBodyVelocity(input: {
  velocity: readonly [number, number] | null;
  /** World-space model center, or null when no model is loaded. */
  origin: Vec3 | null;
}): BodyVelocityVector | null {
  const { velocity, origin } = input;
  if (origin === null || velocity === null) return null;
  const vx = velocity[0];
  const vy = velocity[1];
  if (!Number.isFinite(vx) || !Number.isFinite(vy)) return null;
  const speed = Math.hypot(vx, vy);
  if (speed < MIN_BODY_VELOCITY_MPS) return null;
  return {
    origin,
    direction: [vx / speed, vy / speed, 0],
    speedMps: speed,
    bodyLengthM: speed * BODY_VELOCITY_METERS_PER_MPS,
  };
}
