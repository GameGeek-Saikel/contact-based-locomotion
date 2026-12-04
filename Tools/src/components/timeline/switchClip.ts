import { inferClipRole } from "../../core/animation/clipSelection";
import { usePlaybackStore } from "../../state/playbackStore";
import { useStudioStore } from "../../state/studioStore";
import type { ClipInfo } from "../../types/asset";

/**
 * Bind an animation clip to the preview and the analysis.
 *
 * The controller stops the previous action and resets the time inside `setClip`; the studio
 * actions then trigger the debounced analysis for the new clip.
 */
export function switchTimelineClip(clip: ClipInfo): void {
  const studio = useStudioStore.getState();
  if (studio.clip.name === clip.name) return;
  const clips = studio.asset.meta?.clips ?? [];
  const index = clips.findIndex((entry) => entry.name === clip.name);
  studio.setActiveClip(clip.name, index, clip.duration);
  studio.setClipRole(inferClipRole(clip.name));
  studio.selectAnimationForClip(clip.name);
  usePlaybackStore.getState().setClip(clip.name);
}
