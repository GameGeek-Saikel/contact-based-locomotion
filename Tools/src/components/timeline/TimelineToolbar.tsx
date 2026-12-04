import { useEffect, useRef, useState } from "react";
import { createPortal } from "react-dom";
import type { CSSProperties, ReactNode, RefObject } from "react";
import { formatTimecode } from "../../lib/format";
import { useT } from "../../i18n/react";
import { usePlaybackStore } from "../../state/playbackStore";
import { useStudioStore } from "../../state/studioStore";
import type { LoopMode } from "../../types/common";
import {
  jumpTimeline,
  stepTimelineFrames,
  toggleTimelinePlayback,
} from "./playbackActions";
import {
  LoopIcon,
  OnceIcon,
  PauseIcon,
  PingPongIcon,
  PlayIcon,
  ReverseIcon,
  SkipEndIcon,
  SkipStartIcon,
  SpeedIcon,
  StepBackIcon,
  StepForwardIcon,
} from "./timelineIcons";

/** Preset speeds shown in the playback speed sheet. */
const SPEED_PRESETS: readonly number[] = [0.25, 0.5, 1, 2, 4];

/** Speed range and slider step, in multiples of authored speed. */
const SPEED_MIN = 0.1;
const SPEED_MAX = 4;
const SPEED_STEP = 0.05;

/** Width of the playback speed sheet, CSS pixels. */
const SPEED_PANEL_WIDTH = 320;

/** Loop modes in the order the toggle button cycles through them. */
const LOOP_MODES: readonly LoopMode[] = ["once", "loop", "pingpong"];

/** Message id for the short label of a loop mode. */
const LOOP_MODE_LABEL_KEYS: Record<LoopMode, string> = {
  once: "timeline-loop-once",
  loop: "timeline-loop-loop",
  pingpong: "timeline-loop-pingpong",
};

/** Message id for the tooltip copy of a loop mode. */
const LOOP_MODE_HINT_KEYS: Record<LoopMode, string> = {
  once: "timeline-loop-once-hint",
  loop: "timeline-loop-loop-hint",
  pingpong: "timeline-loop-pingpong-hint",
};

/** Format a speed multiplier without trailing zeros. */
function formatSpeed(value: number): string {
  if (!Number.isFinite(value)) return "1";
  return value.toFixed(2).replace(/0+$/, "").replace(/\.$/, "");
}

export interface TimelineToolbarProps {
  duration: number;
  frameRate: number;
  timecodeRef: RefObject<HTMLSpanElement | null>;
}

/** Transport, loop-mode toggle, speed, and timecode. */
export function TimelineToolbar(props: TimelineToolbarProps): React.JSX.Element {
  const t = useT();
  const { duration, frameRate, timecodeRef } = props;
  const clipName = useStudioStore((state) => state.clip.name);
  const playback = useStudioStore((state) => state.playback);
  const updatePlayback = useStudioStore((state) => state.updatePlayback);
  const playing = usePlaybackStore((state) => state.playing);

  const canPlay = clipName !== null && duration > 0;
  const reversed = playback.direction === -1;

  return (
    <div className="timeline__toolbar">
      <div className="timeline__group timeline__transport" role="group" aria-label={t("playback-controls-label")}>
        <TransportButton
          label={t("playback-reverse")}
          title={reversed ? t("playback-reverse-on") : t("playback-reverse-off")}
          active={reversed}
          onClick={() => updatePlayback({ direction: reversed ? 1 : -1 })}
        >
          <ReverseIcon />
        </TransportButton>
        <TransportButton label={t("playback-jump-start")} title={t("playback-jump-start-title")} disabled={!canPlay} onClick={() => jumpTimeline("start")}>
          <SkipStartIcon />
        </TransportButton>
        <TransportButton label={t("playback-step-back")} title={t("playback-step-back-title")} disabled={!canPlay} onClick={() => stepTimelineFrames(-1)}>
          <StepBackIcon />
        </TransportButton>
        <button
          type="button"
          className="timeline__play"
          data-playing={playing}
          disabled={!canPlay}
          aria-label={playing ? t("playback-pause") : t("playback-play")}
          title={playing ? t("playback-pause-title") : t("playback-play-title")}
          onClick={() => toggleTimelinePlayback()}
        >
          {playing ? <PauseIcon /> : <PlayIcon />}
        </button>
        <TransportButton label={t("playback-step-forward")} title={t("playback-step-forward-title")} disabled={!canPlay} onClick={() => stepTimelineFrames(1)}>
          <StepForwardIcon />
        </TransportButton>
        <TransportButton label={t("playback-jump-end")} title={t("playback-jump-end-title")} disabled={!canPlay} onClick={() => jumpTimeline("end")}>
          <SkipEndIcon />
        </TransportButton>
        <LoopModeButton mode={playback.loopMode} onChange={(loopMode) => updatePlayback({ loopMode })} />
      </div>

      <SpeedMenu
        speed={playback.speed}
        onChange={(speed) => updatePlayback({ speed })}
      />

      <div className="timeline__timecode" role="group" aria-label={t("timeline-timecode-label", { fps: frameRate })}>
        <span ref={timecodeRef} className="timeline__timecode-main mono" />
        <span className="timeline__timecode-total mono" aria-hidden="true">
          / {formatTimecode(duration, frameRate)}
        </span>
        <span className="timeline__timecode-fps">{frameRate} fps</span>
      </div>
    </div>
  );
}

interface TransportButtonProps {
  label: string;
  title: string;
  disabled?: boolean;
  active?: boolean;
  onClick: () => void;
  children: ReactNode;
}

function TransportButton(props: TransportButtonProps): React.JSX.Element {
  const { label, title, disabled, active, onClick, children } = props;
  return (
    <button
      type="button"
      className="timeline__icon-btn"
      aria-label={label}
      title={title}
      aria-pressed={active === undefined ? undefined : active}
      data-active={active === true}
      disabled={disabled}
      onClick={onClick}
    >
      {children}
    </button>
  );
}

interface LoopModeButtonProps {
  mode: LoopMode;
  onChange: (mode: LoopMode) => void;
}

/** One button that cycles once, loop, and ping-pong; the icon shows the current mode. */
function LoopModeButton(props: LoopModeButtonProps): React.JSX.Element {
  const t = useT();
  const { mode, onChange } = props;
  const index = LOOP_MODES.indexOf(mode);
  const next = LOOP_MODES[(index + 1) % LOOP_MODES.length] ?? "once";
  const modeLabel = t(LOOP_MODE_LABEL_KEYS[mode]);
  const nextLabel = t(LOOP_MODE_LABEL_KEYS[next]);
  return (
    <TransportButton
      label={t("playback-loop-mode-label", { mode: modeLabel })}
      title={t("playback-loop-mode-title", {
        hint: t(LOOP_MODE_HINT_KEYS[mode]),
        mode: nextLabel,
      })}
      onClick={() => onChange(next)}
    >
      {mode === "loop" ? <LoopIcon /> : mode === "pingpong" ? <PingPongIcon /> : <OnceIcon />}
    </TransportButton>
  );
}

interface SpeedMenuProps {
  speed: number;
  onChange: (speed: number) => void;
}

/** Fixed viewport placement of the speed sheet, measured from the trigger each time it opens. */
interface SpeedPanelPosition {
  left: number;
  bottom: number;
  width: number;
}

/**
 * Playback speed button.
 *
 * The trigger shows the live multiplier. The sheet mirrors the YouTube speed menu: title, large
 * current value, slider, and preset pills. It portals to the body because the timeline dock clips
 * its own overflow, and opens upward from the trigger.
 */
function SpeedMenu(props: SpeedMenuProps): React.JSX.Element {
  const t = useT();
  const { speed, onChange } = props;
  const [open, setOpen] = useState(false);
  const [position, setPosition] = useState<SpeedPanelPosition | null>(null);
  const triggerRef = useRef<HTMLButtonElement>(null);
  const panelRef = useRef<HTMLDivElement>(null);
  const sliderRef = useRef<HTMLInputElement>(null);

  const openPanel = (): void => {
    const trigger = triggerRef.current;
    if (trigger === null) return;
    const rect = trigger.getBoundingClientRect();
    const width = SPEED_PANEL_WIDTH;
    setPosition({
      left: Math.max(8, Math.min(rect.left + rect.width / 2 - width / 2, window.innerWidth - width - 8)),
      bottom: window.innerHeight - rect.top + 8,
      width,
    });
    setOpen(true);
  };

  const close = (): void => {
    setOpen(false);
    triggerRef.current?.focus();
  };

  useEffect(() => {
    if (!open) return;
    sliderRef.current?.focus();
    const onPointerDown = (event: PointerEvent): void => {
      const target = event.target;
      if (!(target instanceof Node)) return;
      if (panelRef.current?.contains(target) === true) return;
      if (triggerRef.current?.contains(target) === true) return;
      setOpen(false);
    };
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key !== "Escape") return;
      setOpen(false);
      triggerRef.current?.focus();
    };
    const onResize = (): void => setOpen(false);
    document.addEventListener("pointerdown", onPointerDown);
    document.addEventListener("keydown", onKeyDown);
    window.addEventListener("resize", onResize);
    return () => {
      document.removeEventListener("pointerdown", onPointerDown);
      document.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("resize", onResize);
    };
  }, [open]);

  const setSpeed = (value: number): void => {
    if (!Number.isFinite(value)) return;
    const clamped = Math.min(SPEED_MAX, Math.max(SPEED_MIN, value));
    onChange(Number(clamped.toFixed(2)));
  };

  const fill = ((speed - SPEED_MIN) / (SPEED_MAX - SPEED_MIN)) * 100;

  const panel = open
    ? createPortal(
        <div
          ref={panelRef}
          className="timeline__speed-panel"
          role="dialog"
          aria-label={t("playback-speed")}
          style={
            position === null
              ? undefined
              : { left: position.left, bottom: position.bottom, width: position.width }
          }
        >
          <div className="timeline__speed-head">
            <span className="timeline__speed-title">{t("playback-speed")}</span>
          </div>
          <div className="timeline__speed-value mono">{speed.toFixed(2)}×</div>
          <input
            ref={sliderRef}
            type="range"
            className="timeline__speed-slider"
            min={SPEED_MIN}
            max={SPEED_MAX}
            step={SPEED_STEP}
            value={speed}
            aria-label={t("playback-speed-slider")}
            style={{ "--speed-fill": fill + "%" } as CSSProperties}
            onChange={(event) => setSpeed(Number(event.target.value))}
          />
          <div className="timeline__speed-presets">
            {SPEED_PRESETS.map((preset) => (
              <button
                key={preset}
                type="button"
                className="timeline__speed-preset"
                aria-pressed={Math.abs(speed - preset) < 1e-6}
                aria-label={t("playback-speed-preset", { speed: formatSpeed(preset) })}
                onClick={() => setSpeed(preset)}
              >
                {formatSpeed(preset)}×
              </button>
            ))}
          </div>
        </div>,
        document.body,
      )
    : null;

  return (
    <div className="timeline__speed-menu">
      <button
        ref={triggerRef}
        type="button"
        className="timeline__speed-trigger"
        aria-haspopup="dialog"
        aria-expanded={open}
        title={t("playback-speed-title", { speed: formatSpeed(speed) })}
        onClick={() => {
          if (open) close();
          else openPanel();
        }}
      >
        <span className="timeline__speed-trigger-icon" aria-hidden="true">
          <SpeedIcon />
        </span>
        <span className="mono">{formatSpeed(speed)}×</span>
        <span className="sr-only">{t("playback-speed")}</span>
      </button>
      {panel}
    </div>
  );
}
