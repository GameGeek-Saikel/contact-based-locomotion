/**
 * Visible motion of the CBL preview.
 *
 * The CBL replay is the only body track the preview shows. The character follows the forward
 * replay of the authored contact rows; without a replay the character stays at the origin and
 * the clip plays in place. The measured reference body is analysis data for the row fit and is
 * never a visible motion source.
 */

/** Body track that supplies the visible character's travel. */
export type PreviewMotionSource = "drive" | "none";

/** Inputs of the visible-motion composition. */
export interface PreviewMotionInput {
  /** CBL replay body displacement at the current frame, or null when no replay is available. */
  driveOffset: readonly [number, number] | null;
}

/** Character offset for one frame. */
export interface PreviewMotion {
  /** Offset applied to the character holder, world XY, m. */
  worldOffset: [number, number];
  /** Body track that drives the holder. */
  source: PreviewMotionSource;
}

/** Choose the visible body track. */
export function resolvePreviewMotion(input: PreviewMotionInput): PreviewMotion {
  const drive = input.driveOffset;
  return {
    worldOffset: drive === null ? [0, 0] : [drive[0], drive[1]],
    source: drive === null ? "none" : "drive",
  };
}
