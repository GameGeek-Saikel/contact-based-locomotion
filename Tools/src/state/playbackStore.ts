import { create } from "zustand";
import { playbackController } from "../core/animation/playbackController";

/** High-frequency playback state. Kept out of the studio store so per-frame updates stay cheap. */
export interface PlaybackState {
  /** Current clip time, seconds. */
  time: number;
  /** Clip duration, seconds. */
  duration: number;
  /** True while the clip advances. */
  playing: boolean;
  /** Bound clip name, or null. */
  clipName: string | null;
}

/** Playback actions. They write through to the controller and mirror the result into state. */
export interface PlaybackActions {
  /** Called by the render loop once per frame with the controller time. */
  syncFrame: () => void;
  play: () => void;
  pause: () => void;
  toggle: () => void;
  seek: (time: number) => void;
  seekBy: (deltaSeconds: number) => void;
  stepFrames: (frames: number, frameRate?: number) => void;
  goToStart: () => void;
  goToEnd: () => void;
  setClip: (clipName: string | null) => void;
  reset: () => void;
}

const initial: PlaybackState = { time: 0, duration: 0, playing: false, clipName: null };

/** Playback store. The render loop calls syncFrame; every other action writes to the controller. */
export const usePlaybackStore = create<PlaybackState & PlaybackActions>()((set, get) => ({
  ...initial,
  syncFrame: () => {
    const time = playbackController.getTime();
    const duration = playbackController.getDuration();
    const playing = playbackController.isPlaying();
    const clipName = playbackController.getClipName();
    const current = get();
    if (
      current.time !== time ||
      current.duration !== duration ||
      current.playing !== playing ||
      current.clipName !== clipName
    ) {
      set({ time, duration, playing, clipName });
    }
  },
  play: () => {
    playbackController.play();
    set({ playing: true });
  },
  pause: () => {
    playbackController.pause();
    set({ playing: false, time: playbackController.getTime() });
  },
  toggle: () => {
    if (playbackController.isPlaying()) {
      playbackController.pause();
      set({ playing: false });
    } else if (playbackController.hasClip()) {
      playbackController.play();
      set({ playing: true });
    }
  },
  seek: (time: number) => {
    playbackController.seek(time);
    set({ time: playbackController.getTime() });
  },
  seekBy: (deltaSeconds: number) => {
    playbackController.seekBy(deltaSeconds);
    set({ time: playbackController.getTime() });
  },
  stepFrames: (frames: number, frameRate = 30) => {
    const rate = Number.isFinite(frameRate) && frameRate > 0 ? frameRate : 30;
    playbackController.pause();
    // Quantize the target to a frame boundary so repeated arrow steps do not accumulate drift.
    const target = Math.round((playbackController.getTime() + frames / rate) * rate) / rate;
    playbackController.seek(target);
    set({ time: playbackController.getTime(), playing: false });
  },
  goToStart: () => {
    playbackController.seek(0);
    set({ time: playbackController.getTime() });
  },
  goToEnd: () => {
    playbackController.seek(playbackController.getDuration());
    set({ time: playbackController.getTime() });
  },
  setClip: (clipName: string | null) => {
    playbackController.setClip(clipName);
    set({
      clipName: playbackController.getClipName(),
      time: playbackController.getTime(),
      duration: playbackController.getDuration(),
      playing: playbackController.isPlaying(),
    });
  },
  reset: () => {
    set({ ...initial });
  },
}));
