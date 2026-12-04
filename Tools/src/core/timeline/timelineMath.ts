import { t } from "../../i18n";
import type { AnalysisResult, GaitEventKind } from "../../types/analysis";
import type { Foot } from "../../types/common";

/**
 * Pure timeline geometry, ruler ticks, and the analysis-to-lane model.
 *
 * The canvas renderer, the tooltip, and the keyboard handlers all read this module, so time
 * mapping and marker extraction have exactly one definition.
 */

/** Frame rate used when a caller has no configured rate. */
export const DEFAULT_FRAME_RATE = 30;

/** Candidate major tick steps in seconds, finest first. */
const MAJOR_STEPS: readonly number[] = [
  1 / 30,
  1 / 20,
  1 / 15,
  0.1,
  0.2,
  0.25,
  0.5,
  1,
  2,
  5,
  10,
  15,
  30,
  60,
  120,
  300,
  600,
  1200,
  1800,
  3600,
  7200,
];

/** Default minimum distance between two major tick labels, in CSS pixels. */
const DEFAULT_MIN_LABEL_SPACING = 64;

/** Hard cap on generated ticks so a pathological duration cannot build a huge array. */
const MAX_TICKS = 400;

/** One ruler tick. */
export interface TickMark {
  /** Tick time in seconds. */
  timeS: number;
  /** Position across the timeline as a 0..1 ratio. */
  ratio: number;
  /** Major ticks get a label and a grid line; minor ticks only a short mark. */
  major: boolean;
}

/** Clamp a time into `[0, duration]`. A non-positive duration collapses to 0. */
export function clampTime(time: number, duration: number): number {
  if (!Number.isFinite(time) || !Number.isFinite(duration) || duration <= 0) return 0;
  return Math.min(duration, Math.max(0, time));
}

/** Convert a time to a 0..1 ratio across the given duration. */
export function timeToRatio(time: number, duration: number): number {
  if (!Number.isFinite(duration) || duration <= 0) return 0;
  return clampTime(time, duration) / duration;
}

/** Convert a 0..1 ratio back into seconds. */
export function ratioToTime(ratio: number, duration: number): number {
  if (!Number.isFinite(duration) || duration <= 0 || !Number.isFinite(ratio)) return 0;
  return Math.min(1, Math.max(0, ratio)) * duration;
}

/** Frame duration for a configured rate; falls back to 1/30 s. */
export function frameDuration(frameRate: number): number {
  return Number.isFinite(frameRate) && frameRate > 0 ? 1 / frameRate : 1 / DEFAULT_FRAME_RATE;
}

/** Frame index of a time, rounded to the nearest frame and never negative. */
export function frameIndexAt(time: number, frameRate: number): number {
  const rate = Number.isFinite(frameRate) && frameRate > 0 ? frameRate : DEFAULT_FRAME_RATE;
  if (!Number.isFinite(time)) return 0;
  return Math.max(0, Math.round(Math.max(0, time) * rate));
}

/** Snap a time to the nearest frame boundary. */
export function snapToFrame(time: number, frameRate: number): number {
  const step = frameDuration(frameRate);
  if (!Number.isFinite(time)) return 0;
  return Math.max(0, Math.round(time / step) * step);
}

/** Pick the finest major step that still keeps tick labels at least `minSpacingPx` apart. */
export function chooseMajorStep(
  duration: number,
  widthPx: number,
  minSpacingPx = DEFAULT_MIN_LABEL_SPACING,
): number {
  if (!(duration > 0) || !(widthPx > 0)) return 0;
  const spacing = Number.isFinite(minSpacingPx) && minSpacingPx > 0 ? minSpacingPx : DEFAULT_MIN_LABEL_SPACING;
  let last = MAJOR_STEPS[0] ?? 1;
  for (const step of MAJOR_STEPS) {
    last = step;
    if ((duration / step) * spacing <= widthPx) return step;
  }
  return last;
}

/**
 * Build ruler ticks for one duration and pixel width.
 *
 * Major steps subdivide into five minor steps so the ruler keeps a readable rhythm at any
 * duration; `MAX_TICKS` bounds the work for very fine steps.
 */
export function buildTicks(
  duration: number,
  widthPx: number,
  minSpacingPx = DEFAULT_MIN_LABEL_SPACING,
): { majorStep: number; ticks: TickMark[] } {
  if (!(duration > 0) || !(widthPx > 0)) return { majorStep: 0, ticks: [] };
  const majorStep = chooseMajorStep(duration, widthPx, minSpacingPx);
  if (!(majorStep > 0)) return { majorStep: 0, ticks: [] };
  const minorStep = majorStep / 5;
  const tickCount = Math.min(Math.ceil(duration / minorStep) + 1, MAX_TICKS);
  const ticks: TickMark[] = [];
  for (let index = 0; index < tickCount; index += 1) {
    const raw = index * minorStep;
    if (raw > duration + 1e-9) break;
    const timeS = Math.min(raw, duration);
    ticks.push({ timeS, ratio: timeToRatio(timeS, duration), major: index % 5 === 0 });
  }
  return { majorStep, ticks };
}

/** True when a tick step lands on whole frames, so frame-number labels are exact. */
function isFrameAligned(step: number, frameRate: number): boolean {
  const frames = step * frameRate;
  return Math.abs(frames - Math.round(frames)) < 1e-6;
}

/**
 * Format a ruler label.
 *
 * Sub-frame steps can print frame numbers, but only when the step lands on whole frames;
 * otherwise fractional seconds are the only honest label.
 */
export function formatRulerLabel(timeS: number, majorStep: number, frameRate: number): string {
  const rate = Number.isFinite(frameRate) && frameRate > 0 ? frameRate : DEFAULT_FRAME_RATE;
  if (!(majorStep > 0) || !Number.isFinite(timeS)) return "";
  if (majorStep < 0.1 && isFrameAligned(majorStep, rate)) return String(Math.round(timeS * rate));
  if (majorStep >= 1) return String(Math.round(timeS));
  const digits = majorStep === 0.25 || majorStep < 0.2 ? 2 : 1;
  return timeS
    .toFixed(digits)
    .replace(/0+$/, "")
    .replace(/\.$/, "");
}

/** Analysis lifecycle, mirrored from `AnalysisSlice.status`. */
export type TimelineAnalysisStatus = "idle" | "running" | "ready" | "expired" | "failed";

/** One contact interval, clamped to the bound clip. */
export interface ContactBandModel {
  id: string;
  foot: Foot;
  startS: number;
  endS: number;
  /** False when the analysis flagged the contact as slipping. */
  stable: boolean;
  /** Loop clips: fragments of one boundary-wrapped stance share this id. */
  loopWrapGroup?: string;
  /** True for the fragment at the clip start; it continues the stance from the previous loop. */
  wrapContinuation?: boolean;
}

/** One contact boundary marker, drawn on its foot lane. */
export interface TimelineMarkerModel {
  id: string;
  kind: GaitEventKind;
  timeS: number;
  foot: Foot | null;
  label: string;
}

/** Empty-state copy for the lanes. The reason always explains what is missing. */
export interface TimelineNotice {
  title: string;
  detail: string;
}

/** Everything the lanes draw for one clip. */
export interface TimelineModel {
  /** True when a matching analysis result supplies the lanes. */
  hasAnalysis: boolean;
  /** True when a matching result is shown but is being recomputed. */
  stale: boolean;
  bands: ContactBandModel[];
  leftContactMarkers: TimelineMarkerModel[];
  rightContactMarkers: TimelineMarkerModel[];
  counts: { leftContacts: number; rightContacts: number };
  notice: TimelineNotice | null;
}

/** Inputs for {@link buildTimelineModel}. */
export interface TimelineModelInput {
  result: AnalysisResult | null;
  status: TimelineAnalysisStatus;
  clipName: string | null;
  duration: number;
  error: string | null;
  /** True when the loaded asset has at least one clip; decides the empty-state wording. */
  hasClips: boolean;
}

function emptyModel(notice: TimelineNotice): TimelineModel {
  return {
    hasAnalysis: false,
    stale: false,
    bands: [],
    leftContactMarkers: [],
    rightContactMarkers: [],
    counts: { leftContacts: 0, rightContacts: 0 },
    notice,
  };
}

/**
 * Build the lane model for the bound clip.
 *
 * A result from a different clip is never shown: switching clips leaves the previous result in
 * the store until the next analysis run, and drawing it would misattribute contacts.
 */
export function buildTimelineModel(input: TimelineModelInput): TimelineModel {
  const { result, status, clipName, duration, error, hasClips } = input;
  if (clipName === null) {
    return emptyModel({
      title: t("timeline-notice-no-clip-title"),
      detail: t(hasClips ? "timeline-notice-no-clip-detail" : "timeline-notice-no-clip-empty-detail"),
    });
  }
  if (!(duration > 0)) {
    return emptyModel({
      title: t("timeline-notice-zero-duration-title"),
      detail: t("timeline-notice-zero-duration-detail"),
    });
  }
  const matches = result !== null && result.clipName === clipName;
  if (!matches) {
    let detail = t("timeline-notice-pending-detail");
    if (status === "running") detail = t("timeline-notice-running-detail");
    else if (status === "failed") {
      detail = t("timeline-notice-failed-detail", {
        reason: error ?? t("timeline-notice-unknown-reason"),
      });
    } else if (status === "expired") detail = t("timeline-notice-expired-detail");
    else if (result !== null) detail = t("timeline-notice-waiting-detail", { clip: clipName });
    return emptyModel({ title: t("timeline-notice-no-contact-title"), detail });
  }

  const safeDuration = duration;
  const bands: ContactBandModel[] = [];
  for (const [index, contact] of result.contacts.entries()) {
    if (!Number.isFinite(contact.startTime) || !Number.isFinite(contact.endTime)) continue;
    const startS = Math.max(0, Math.min(safeDuration, contact.startTime));
    const endS = Math.max(startS, Math.min(safeDuration, contact.endTime));
    bands.push({
      id: "band-" + contact.foot + "-" + index,
      foot: contact.foot,
      startS,
      endS,
      stable: contact.stable,
      ...(contact.loopWrapGroup === undefined ? {} : { loopWrapGroup: contact.loopWrapGroup }),
      ...(contact.loopWrapContinuation === true ? { wrapContinuation: true } : {}),
    });
  }
  bands.sort((a, b) => a.startS - b.startS);

  const leftContactMarkers: TimelineMarkerModel[] = [];
  const rightContactMarkers: TimelineMarkerModel[] = [];
  let eventIndex = 0;
  // Only contact boundaries belong to the timeline; jump and gait events stay in the analysis panel.
  for (const event of result.events) {
    if (event.kind !== "contact-start" && event.kind !== "contact-end") continue;
    if (event.foot === undefined || !Number.isFinite(event.time)) continue;
    const timeS = Math.max(0, Math.min(safeDuration, event.time));
    const marker: TimelineMarkerModel = {
      id: "marker-" + (eventIndex += 1),
      kind: event.kind,
      timeS,
      foot: event.foot,
      label:
        event.label.length > 0
          ? event.label
          : t(event.kind === "contact-start" ? "timeline-marker-contact-start" : "timeline-marker-contact-end"),
    };
    const lane = event.foot === "left" ? leftContactMarkers : rightContactMarkers;
    lane.push(marker);
  }
  // Older analysis results may omit contact events; the bands still carry the same boundaries.
  for (const foot of ["left", "right"] as const) {
    const lane = foot === "left" ? leftContactMarkers : rightContactMarkers;
    const hasStart = lane.some((marker) => marker.kind === "contact-start");
    const hasEnd = lane.some((marker) => marker.kind === "contact-end");
    if (hasStart && hasEnd) continue;
    for (const band of bands) {
      if (band.foot !== foot) continue;
      if (!hasStart) {
        lane.push({
          id: "derived-start-" + band.id,
          kind: "contact-start",
          timeS: band.startS,
          foot,
          label: t("timeline-marker-contact-start"),
        });
      }
      if (!hasEnd) {
        lane.push({
          id: "derived-end-" + band.id,
          kind: "contact-end",
          timeS: band.endS,
          foot,
          label: t("timeline-marker-contact-end"),
        });
      }
    }
  }
  const byTime = (a: TimelineMarkerModel, b: TimelineMarkerModel): number => a.timeS - b.timeS;
  leftContactMarkers.sort(byTime);
  rightContactMarkers.sort(byTime);

  return {
    hasAnalysis: true,
    stale: status === "running" || status === "expired",
    bands,
    leftContactMarkers,
    rightContactMarkers,
    counts: {
      // A boundary-wrapped stance is one plant even though it draws two edge fragments.
      leftContacts: bands.filter((band) => band.foot === "left" && band.wrapContinuation !== true).length,
      rightContacts: bands.filter((band) => band.foot === "right" && band.wrapContinuation !== true).length,
    },
    notice: null,
  };
}

/** Nearest marker within `toleranceS` seconds, used by the hover tooltip. */
export function findNearestMarker(
  markers: readonly TimelineMarkerModel[],
  timeS: number,
  toleranceS: number,
): TimelineMarkerModel | null {
  let best: TimelineMarkerModel | null = null;
  let bestDelta = Number.POSITIVE_INFINITY;
  for (const marker of markers) {
    const delta = Math.abs(marker.timeS - timeS);
    if (delta > toleranceS) continue;
    if (delta < bestDelta) {
      best = marker;
      bestDelta = delta;
    }
  }
  return best;
}
