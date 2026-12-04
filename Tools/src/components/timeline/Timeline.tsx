import { useMemo, useRef } from "react";
import type { CSSProperties } from "react";
import { buildTimelineModel } from "../../core/timeline/timelineMath";
import { getLocale } from "../../i18n";
import { useT } from "../../i18n/react";
import { usePlaybackStore } from "../../state/playbackStore";
import { useStudioStore } from "../../state/studioStore";
import type { ClipInfo } from "../../types/asset";
import { Splitter } from "../shell/Splitter";
import { ClipRail } from "./ClipRail";
import { TimelineToolbar } from "./TimelineToolbar";
import { TimelineTracks } from "./TimelineTracks";
import { TIMELINE_RULER_HEIGHT } from "./timelineLayout";
import "./Timeline.css";

/** Empty list kept stable so the rail selector never returns a new array. */
const EMPTY_CLIPS: ClipInfo[] = [];

/**
 * Bottom timeline: animation rail, playback controls, timecode, and the contact lanes.
 *
 * The rail owns clip switching. This component re-renders only for clip, analysis, and transport
 * changes. Current time never enters React state: the tracks update the playhead transform and the
 * timecode text directly from the playback store, so playback does not re-render the page.
 */
export default function Timeline(): React.JSX.Element {
  const t = useT();
  const analysisResult = useStudioStore((state) => state.analysis.result);
  const analysisStatus = useStudioStore((state) => state.analysis.status);
  const analysisError = useStudioStore((state) => state.analysis.error);
  const assetStatus = useStudioStore((state) => state.asset.status);
  const clips = useStudioStore((state) => state.asset.meta?.clips ?? EMPTY_CLIPS);
  const clipName = useStudioStore((state) => state.clip.name);
  const clipDuration = useStudioStore((state) => state.clip.duration);
  const hasClips = useStudioStore((state) => (state.asset.meta?.clips.length ?? 0) > 0);
  const frameRate = useStudioStore((state) => state.playback.frameRate);
  const railWidth = useStudioStore((state) => state.ui.railWidth);
  const setRailWidth = useStudioStore((state) => state.setRailWidth);
  const playbackDuration = usePlaybackStore((state) => state.duration);
  const playbackClipName = usePlaybackStore((state) => state.clipName);
  const duration =
    playbackClipName === clipName && Number.isFinite(playbackDuration) && playbackDuration > 0
      ? playbackDuration
      : clipDuration;
  const timecodeRef = useRef<HTMLSpanElement>(null);
  const locale = getLocale();

  const model = useMemo(
    () =>
      buildTimelineModel({
        result: analysisResult,
        status: analysisStatus,
        clipName,
        duration,
        error: analysisError,
        hasClips,
      }),
    [analysisResult, analysisStatus, clipName, duration, analysisError, hasClips, locale],
  );

  const clipDisabledReason =
    assetStatus === "loading"
      ? t("timeline-rail-disabled-loading")
      : assetStatus === "empty"
        ? t("timeline-rail-disabled-empty")
        : clips.length === 0
          ? t("timeline-rail-disabled-no-clips")
          : null;

  const cssVariables = {
    "--tl-ruler-h": TIMELINE_RULER_HEIGHT + "px",
    "--tl-rail-w": railWidth + "px",
  } as CSSProperties;

  return (
    <section className="timeline" aria-label={t("timeline-region-label")} style={cssVariables}>
      <ClipRail
        clips={clips}
        currentName={clipName}
        disabled={clipDisabledReason !== null || clips.length === 0}
        disabledReason={clipDisabledReason}
      />
      <Splitter
        orientation="vertical"
        label={t("timeline-resize-rail")}
        onDrag={(delta) => setRailWidth(useStudioStore.getState().ui.railWidth + delta)}
        onNudge={(delta) => setRailWidth(useStudioStore.getState().ui.railWidth + delta)}
      />
      <div className="timeline__main">
        <TimelineToolbar
          duration={duration}
          frameRate={frameRate}
          timecodeRef={timecodeRef}
        />
        <TimelineTracks
          model={model}
          duration={duration}
          frameRate={frameRate}
          enabled={clipName !== null && duration > 0}
          timecodeRef={timecodeRef}
        />
      </div>
    </section>
  );
}
