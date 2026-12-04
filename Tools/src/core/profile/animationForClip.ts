import type { ClipRole } from "../../types/common";
import type { AnimationProfile } from "../../types/profile";
import { createDefaultAnimation } from "./defaults";

/**
 * Role used to pick default contacts and binding measures. The animation ID is the
 * semantic key; this role is only an authoring default and is not serialized.
 */
export function roleForClipName(clipName: string): ClipRole {
  const lower = clipName.toLowerCase();
  if (lower.startsWith("idle")) return "idle";
  if (lower.startsWith("walk")) return "walk";
  if (lower.startsWith("jog") || lower.startsWith("sprint") || lower.startsWith("run")) return "run";
  return "custom";
}

/** Create the default animation row for one clip; the clip name is the animation ID. */
export function createAnimationForClip(clipName: string): AnimationProfile {
  return createDefaultAnimation(clipName, roleForClipName(clipName));
}
