import { useCallback, useEffect, useId, useMemo, useRef, useState } from "react";
import type { KeyboardEvent as ReactKeyboardEvent, PointerEvent as ReactPointerEvent, RefObject } from "react";
import {
  buildTicks,
  clampTime,
  findNearestMarker,
  formatRulerLabel,
  ratioToTime,
} from "../../core/timeline/timelineMath";
import type { TimelineMarkerModel, TimelineModel } from "../../core/timeline/timelineMath";
import { getLocale } from "../../i18n";
import { useT } from "../../i18n/react";
import { formatTimecode } from "../../lib/format";
import { usePlaybackStore } from "../../state/playbackStore";
import { drawTracks } from "./drawTracks";
import { computeLaneRects } from "./timelineLayout";
import { readTimelinePalette } from "./timelinePalette";
import type { TimelinePalette } from "./timelinePalette";
import { jumpTimeline, pauseTimelinePlayback, seekTimeline, stepTimelineFrames, toggleTimelinePlayback } from "./playbackActions";


/** Timecode text refreshes at this interval while playing, ms. */
const TIMECODE_REFRESH_MS = 90;

/** Pointer distance in CSS pixels within which the hover time snaps to a contact boundary. */
const SNAP_PX = 8;

/** Hover state of the tracks: pointer position, mapped time, and the nearest contact marker. */
interface HoverState {
  x: number;
  y: number;
  time: number;
  marker: TimelineMarkerModel | null;
}

/** One lane row of the interactive timeline. */
export interface TimelineTracksProps {
  model: TimelineModel;
  duration: number;
  frameRate: number;
  /** True when a clip is bound and its duration is positive. */
  enabled: boolean;
  timecodeRef: RefObject<HTMLSpanElement | null>;
}

/** Ruler, contact lanes, playhead, and pointer or keyboard seeking. */
export function TimelineTracks(props: TimelineTracksProps): React.JSX.Element {
  const t = useT();
  const { model, duration, frameRate, enabled, timecodeRef } = props;
  const locale = getLocale();
  const helpId = useId();
  const summaryId = useId();
  const tracksRef = useRef<HTMLDivElement>(null);
  const playheadRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const draggingRef = useRef(false);
  const lastTextAtRef = useRef(0);
  const [size, setSize] = useState({ width: 0, height: 0 });
  const [hover, setHover] = useState<HoverState | null>(null);
  const [dragging, setDragging] = useState(false);
  const palette = useMemo<TimelinePalette>(() => readTimelinePalette(), []);
  const allMarkers = useMemo(
    () => [...model.leftContactMarkers, ...model.rightContactMarkers],
    [model],
  );
  const ticks = useMemo(() => buildTicks(duration, size.width), [duration, size.width]);
  const lanes = useMemo(() => computeLaneRects(size.height), [size.height]);

  useEffect(() => {
    const element = tracksRef.current;
    if (element === null || typeof ResizeObserver === "undefined") return;
    const observer = new ResizeObserver((entries) => {
      const entry = entries[0];
      if (entry === undefined) return;
      const width = Math.max(0, Math.round(entry.contentRect.width));
      const height = Math.max(0, Math.round(entry.contentRect.height));
      setSize((current) => (current.width === width && current.height === height ? current : { width, height }));
    });
    observer.observe(element);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (canvas === null || size.width <= 0 || size.height <= 0) return;
    const ratio = Math.min(Math.max(window.devicePixelRatio || 1, 1), 3);
    const pixelWidth = Math.max(1, Math.round(size.width * ratio));
    const pixelHeight = Math.max(1, Math.round(size.height * ratio));
    if (canvas.width !== pixelWidth) canvas.width = pixelWidth;
    if (canvas.height !== pixelHeight) canvas.height = pixelHeight;
    const context = canvas.getContext("2d");
    if (context === null) return;
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    drawTracks(context, {
      width: size.width,
      height: size.height,
      duration,
      model,
      palette,
      lanes,
      ticks: ticks.ticks,
    });
  }, [size, duration, model, palette, lanes, ticks]);

  useEffect(() => {
    const width = size.width;
    const fps = frameRate > 0 ? frameRate : 30;
    const update = (forceText: boolean): void => {
      const playback = usePlaybackStore.getState();
      // The clip prop is authoritative for lane geometry; the store mirrors it during playback.
      const currentDuration = duration > 0 ? duration : playback.duration;
      const time = clampTime(playback.time, currentDuration);
      const ratio = currentDuration > 0 ? time / currentDuration : 0;
      if (playheadRef.current !== null) {
        playheadRef.current.style.transform = "translateX(" + ratio * width + "px)";
      }
      const now = performance.now();
      if (!forceText && playback.playing && now - lastTextAtRef.current < TIMECODE_REFRESH_MS) return;
      lastTextAtRef.current = now;
      if (timecodeRef.current !== null) timecodeRef.current.textContent = formatTimecode(time, fps);
      if (tracksRef.current !== null) {
        tracksRef.current.setAttribute("aria-valuenow", time.toFixed(3));
        tracksRef.current.setAttribute(
          "aria-valuetext",
          t("timeline-value-text", {
            timecode: formatTimecode(time, fps),
            milliseconds: Math.round(time * 1000),
          }),
        );
      }
    };
    update(true);
    return usePlaybackStore.subscribe(() => update(false));
  }, [duration, frameRate, locale, size.width, timecodeRef, t]);

  const pointFromEvent = useCallback((event: ReactPointerEvent<HTMLDivElement>) => {
    const element = tracksRef.current;
    if (element === null) return { x: 0, y: 0, ratio: 0 };
    const rect = element.getBoundingClientRect();
    const x = Math.min(Math.max(event.clientX - rect.left, 0), rect.width);
    const y = Math.min(Math.max(event.clientY - rect.top, 0), rect.height);
    return { x, y, ratio: rect.width > 0 ? x / rect.width : 0 };
  }, []);

  const describeHover = useCallback(
    (x: number, y: number, ratio: number, altKey: boolean): HoverState => {
      const storeDuration = usePlaybackStore.getState().duration;
      const currentDuration = duration > 0 ? duration : storeDuration;
      const rawTime = ratioToTime(ratio, currentDuration);
      const tolerance = size.width > 0 ? (SNAP_PX / size.width) * currentDuration : 0;
      // Hover snaps only to contact boundaries, never to a frame grid. Alt disables even that.
      const marker = altKey ? null : findNearestMarker(allMarkers, rawTime, tolerance);
      const time = marker === null ? rawTime : marker.timeS;
      const snappedX = currentDuration > 0 ? (time / currentDuration) * size.width : x;
      return { x: snappedX, y, time, marker };
    },
    [allMarkers, duration, size.width],
  );
  const onPointerDown = (event: ReactPointerEvent<HTMLDivElement>): void => {
    if (!enabled || event.button !== 0) return;
    pauseTimelinePlayback();
    draggingRef.current = true;
    setDragging(true);
    event.currentTarget.setPointerCapture(event.pointerId);
    event.currentTarget.focus({ preventScroll: true });
    const point = pointFromEvent(event);
    const next = describeHover(point.x, point.y, point.ratio, event.altKey);
    setHover(next);
    seekTimeline(next.time);
  };

  const onPointerMove = (event: ReactPointerEvent<HTMLDivElement>): void => {
    if (!enabled) return;
    const point = pointFromEvent(event);
    const next = describeHover(point.x, point.y, point.ratio, event.altKey);
    setHover(next);
    if (!draggingRef.current) return;
    seekTimeline(next.time);
  };

  const onPointerUp = (event: ReactPointerEvent<HTMLDivElement>): void => {
    if (!draggingRef.current) return;
    draggingRef.current = false;
    setDragging(false);
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
    const point = pointFromEvent(event);
    setHover(describeHover(point.x, point.y, point.ratio, event.altKey));
  };

  const onPointerCancel = (event: ReactPointerEvent<HTMLDivElement>): void => {
    if (!draggingRef.current) return;
    draggingRef.current = false;
    setDragging(false);
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
  };

  const onPointerLeave = (): void => {
    if (!draggingRef.current) setHover(null);
  };

  const onKeyDown = (event: ReactKeyboardEvent<HTMLDivElement>): void => {
    if (!enabled || event.target !== event.currentTarget) return;
    const playback = usePlaybackStore.getState();
    const stepSeconds = 10 / (frameRate > 0 ? frameRate : 30);
    switch (event.key) {
      case " ":
      case "Spacebar":
        event.preventDefault();
        event.stopPropagation();
        toggleTimelinePlayback();
        break;
      case "ArrowLeft":
        event.preventDefault();
        event.stopPropagation();
        setHover(null);
        if (event.shiftKey) playback.seekBy(-stepSeconds);
        else stepTimelineFrames(-1);
        break;
      case "ArrowRight":
        event.preventDefault();
        event.stopPropagation();
        setHover(null);
        if (event.shiftKey) playback.seekBy(stepSeconds);
        else stepTimelineFrames(1);
        break;
      case "Home":
        event.preventDefault();
        event.stopPropagation();
        setHover(null);
        jumpTimeline("start");
        break;
      case "End":
        event.preventDefault();
        event.stopPropagation();
        setHover(null);
        jumpTimeline("end");
        break;
      default:
        break;
    }
  };

  const majorTicks = ticks.ticks.filter((tick) => tick.major);
  const hoverMarker = hover?.marker ?? null;
  const hoverColor = hoverMarker === null ? null : markerColor(hoverMarker, palette);
  const tooltipX = hover === null ? 0 : Math.min(Math.max(hover.x, 92), Math.max(92, size.width - 92));
  const tooltipY = hover === null ? 0 : Math.max(2, hover.y - 36);

  // The two rulers share the same ticks; only the label strip they render into changes.
  const renderRulerLabels = (bottom: boolean): React.JSX.Element => (
    <div className={"timeline__ruler-labels" + (bottom ? " timeline__ruler-labels--bottom" : "")} aria-hidden="true">
      {majorTicks.map((tick) => {
        const x = tick.ratio * size.width;
        const edgeClass = x < 16 ? " timeline__ruler-label--start" : x > size.width - 16 ? " timeline__ruler-label--end" : "";
        return (
          <span
            key={tick.timeS.toFixed(4)}
            className={"timeline__ruler-label" + edgeClass}
            style={{ left: tick.ratio * 100 + "%" }}
          >
            {formatRulerLabel(tick.timeS, ticks.majorStep, frameRate)}
          </span>
        );
      })}
    </div>
  );

  return (
    <div className="timeline__body">
      <div className="timeline__row-rules" aria-hidden="true">
        <span
          className="timeline__row-rule timeline__row-rule--strong"
          style={{ top: lanes.ruler.top + lanes.ruler.height }}
        />
        <span className="timeline__row-rule" style={{ top: lanes.right.top }} />
        <span
          className="timeline__row-rule timeline__row-rule--strong"
          style={{ top: lanes.rulerBottom.top }}
        />
      </div>
      <div className="timeline__labels" aria-hidden="true">
        <div className="timeline__label timeline__label--left">{t("timeline-lane-left")}</div>
        <div className="timeline__label timeline__label--right">{t("timeline-lane-right")}</div>
        <div className="timeline__label-spacer" />
      </div>

      <div
        ref={tracksRef}
        className="timeline__tracks"
        role="slider"
        tabIndex={enabled ? 0 : -1}
        aria-label={t("timeline-seek-label")}
        aria-valuemin={0}
        aria-valuemax={Math.max(0, duration)}
        aria-valuenow={0}
        aria-valuetext={t("timeline-zero-time")}
        aria-disabled={!enabled}
        aria-keyshortcuts="ArrowLeft ArrowRight Shift+ArrowLeft Shift+ArrowRight Home End Space"
        aria-describedby={helpId + " " + summaryId}
        onPointerDown={onPointerDown}
        onPointerMove={onPointerMove}
        onPointerUp={onPointerUp}
        onPointerCancel={onPointerCancel}
        onPointerLeave={onPointerLeave}
        onKeyDown={onKeyDown}
      >
        <canvas ref={canvasRef} className="timeline__canvas" aria-hidden="true" />
        {renderRulerLabels(false)}
        {renderRulerLabels(true)}
        {hover !== null && enabled && (
          <div
            className="timeline__hover-line"
            data-snap={hover.marker !== null}
            style={{ transform: "translateX(" + hover.x + "px)" }}
          />
        )}
        <div ref={playheadRef} className="timeline__playhead" data-dragging={dragging} />
        {hover !== null && enabled && (
          <div className="timeline__tooltip" style={{ left: tooltipX, top: tooltipY }}>
            <span className="timeline__tooltip-time mono">{formatTimecode(hover.time, frameRate)}</span>
            <span className="timeline__tooltip-sub mono">
              {t("timeline-tooltip-sub", {
                frame: Math.round(hover.time * (frameRate > 0 ? frameRate : 30)),
                milliseconds: Math.round(hover.time * 1000),
              })}
            </span>
            {hoverMarker !== null && (
              <span className="timeline__tooltip-marker">
                <span className="timeline__tooltip-dot" style={{ background: hoverColor ?? "transparent" }} />
                {hoverMarker.label}
              </span>
            )}
          </div>
        )}
        {model.stale && enabled && <div className="timeline__stale">{t("timeline-stale")}</div>}
        {model.notice !== null && (
          <div className="timeline__notice" role="status">
            <div className="timeline__notice-card">
              <strong>{model.notice.title}</strong>
              <span>{model.notice.detail}</span>
            </div>
          </div>
        )}
      </div>
      <p id={helpId} className="sr-only">
        {t("timeline-keyboard-help")}
      </p>
      <p id={summaryId} className="sr-only">
        {t("timeline-contact-summary", {
          left: model.counts.leftContacts,
          right: model.counts.rightContacts,
        })}
      </p>
    </div>
  );
}

/** Marker color that matches the contact bar of its foot. */
function markerColor(marker: TimelineMarkerModel, palette: TimelinePalette): string {
  if (marker.kind === "contact-start" || marker.kind === "contact-end") {
    return marker.foot === "right" ? palette.right : palette.left;
  }
  return palette.textMuted;
}
