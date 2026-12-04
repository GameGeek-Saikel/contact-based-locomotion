import { usePlaybackStore } from "../../state/playbackStore";
import { useStudioStore } from "../../state/studioStore";
import { frameDuration } from "../../core/timeline/timelineMath";

/**
 * Timeline playback commands.
 *
 * These wrap the store actions so the buttons and the keyboard handlers share one behavior,
 * including the restart at a once-mode endpoint that the controller intentionally leaves paused.
 */

/** Start or stop playback. In once mode a second press at the endpoint rewinds first. */
export function toggleTimelinePlayback(): void {
  const playback = usePlaybackStore.getState();
  if (playback.playing) {
    playback.pause();
    return;
  }
  const duration = playback.duration;
  if (!(duration > 0)) return;
  const settings = useStudioStore.getState().playback;
  const epsilon = Math.max(1e-4, frameDuration(settings.frameRate) / 4);
  if (settings.loopMode === "once") {
    if (settings.direction === 1 && playback.time >= duration - epsilon) playback.seek(0);
    else if (settings.direction === -1 && playback.time <= epsilon) playback.seek(duration);
  }
  playback.play();
}

/** Step by whole frames, positive forward. The step pauses playback. */
export function stepTimelineFrames(frames: number): void {
  const playback = usePlaybackStore.getState();
  if (!(playback.duration > 0) || !Number.isFinite(frames)) return;
  playback.stepFrames(Math.trunc(frames), useStudioStore.getState().playback.frameRate);
}

/** Jump to the first or last frame of the clip. */
export function jumpTimeline(edge: "start" | "end"): void {
  const playback = usePlaybackStore.getState();
  if (!(playback.duration > 0)) return;
  if (edge === "start") playback.goToStart();
  else playback.goToEnd();
}

/** Seek to an absolute time, clamped into the clip range by the store. */
export function seekTimeline(time: number): void {
  const playback = usePlaybackStore.getState();
  if (!(playback.duration > 0) || !Number.isFinite(time)) return;
  playback.seek(time);
}

/** Pause playback without changing the current time. */
export function pauseTimelinePlayback(): void {
  const playback = usePlaybackStore.getState();
  if (playback.playing) playback.pause();
}
