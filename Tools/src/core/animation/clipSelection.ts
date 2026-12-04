import type { ClipRole } from "../../types/common";
import type { ClipInfo } from "../../types/asset";

/** Infer a clip role from its name. */
export function inferClipRole(name: string): ClipRole {
  const lower = name.toLowerCase();
  if (lower.includes("jump") || lower.includes("land")) return "jump";
  if (lower.includes("idle") || lower.includes("stand")) return "idle";
  if (lower.includes("sprint") || lower.includes("run")) return "run";
  if (lower.includes("jog")) return "jog";
  if (lower.includes("walk")) return "walk";
  return "custom";
}

/** Preferred clip names for the first preview, most specific first. */
const DEFAULT_CLIP_PREFERENCES = [
  "walk_fwd_loop",
  "walk_loop",
  "walk",
  "idle_loop",
  "idle",
] as const;

/** Pick the clip shown after an import. */
export function pickDefaultClip(clips: ClipInfo[]): ClipInfo | null {
  if (clips.length === 0) return null;
  for (const preference of DEFAULT_CLIP_PREFERENCES) {
    const match = clips.find((clip) => clip.name.toLowerCase() === preference);
    if (match !== undefined) return match;
  }
  for (const preference of DEFAULT_CLIP_PREFERENCES) {
    const match = clips.find((clip) => clip.name.toLowerCase().includes(preference));
    if (match !== undefined) return match;
  }
  return clips[0] ?? null;
}

/** Find the clip bound to a role, if the asset has one. */
export function findClipForRole(clips: ClipInfo[], role: ClipRole): ClipInfo | null {
  if (role === "custom") return null;
  return clips.find((clip) => inferClipRole(clip.name) === role) ?? null;
}
