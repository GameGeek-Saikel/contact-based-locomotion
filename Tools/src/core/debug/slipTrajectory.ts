import { t } from "../../i18n";
import type { AnalysisResult } from "../../types/analysis";
import { FEET } from "../../types/common";
import type { Foot, Vec3 } from "../../types/common";

/** Maximum rendered points per slip path; longer stances are decimated evenly. */
export const MAX_SLIP_PATH_POINTS = 320;

/** World-space slip path of one foot in its current contact. */
export interface SlipPath {
  foot: Foot;
  /** Residual displacement of the least-slipping sole point, starting at the touchdown point. */
  points: Vec3[];
  /** Sample time of each rendered point, s. */
  times: number[];
  /** Accumulated slip distance at each rendered point, m. */
  cumulativeM: number[];
  /** World foot position at each rendered point, used for the distance label. */
  footPositions: Vec3[];
}

/** One distance label next to a foot. */
export interface SlipLabel {
  foot: Foot;
  text: string;
  position: Vec3;
  distanceM: number;
}

/** Read one XY offset, falling back to zero when the caller has no moving body offset. */
function readOffset(
  offsetAtTime: ((time: number) => [number, number] | null) | undefined,
  time: number,
): [number, number] {
  const offset = offsetAtTime?.(time);
  if (offset === null || offset === undefined) return [0, 0];
  return [Number.isFinite(offset[0]) ? offset[0] : 0, Number.isFinite(offset[1]) ? offset[1] : 0];
}

/** Index of the lowest sole point at one sample; ties keep the first point. */
function lowestPointIndex(points: Float32Array, pointCount: number, stride: number, index: number): number {
  let lowest = 0;
  let lowestZ = Number.POSITIVE_INFINITY;
  const base = index * stride;
  for (let point = 0; point < pointCount; point += 1) {
    const z = points[base + point * 3 + 2] ?? Number.POSITIVE_INFINITY;
    if (Number.isFinite(z) && z < lowestZ) {
      lowestZ = z;
      lowest = point;
    }
  }
  return lowest;
}

/** One point of one sample. */
function pointAt(points: Float32Array, stride: number, index: number, point: number): [number, number, number] {
  const base = index * stride + point * 3;
  return [points[base] ?? 0, points[base + 1] ?? 0, points[base + 2] ?? 0];
}

/** Foot reference position used for the label. */
function footPositionAt(
  series: AnalysisResult["series"],
  foot: Foot,
  index: number,
  offset: readonly [number, number],
): Vec3 {
  const packed = series.feet[foot].position;
  return [
    (packed[index * 3] ?? 0) + offset[0],
    (packed[index * 3 + 1] ?? 0) + offset[1],
    packed[index * 3 + 2] ?? 0,
  ];
}

/**
 * Build the current contact slip path of each foot.
 *
 * The analysis cannot report where a foot slipped, only how far. This function replays the same
 * per-frame minimum-residual rule on the visible sole: at each frame it picks the material point
 * that moves least after the body offset is removed, and accumulates that residual as the path.
 * A planted foot therefore stays at its touchdown point, while a dragging foot draws the drift.
 */
export function computeCurrentSlipPaths(input: {
  analysis: Pick<AnalysisResult, "series" | "contacts"> | null;
  time: number;
  offsetAtTime?: (time: number) => [number, number] | null;
  maxPoints?: number;
}): SlipPath[] {
  const { analysis, time, offsetAtTime } = input;
  if (analysis === null) return [];
  const { series, contacts } = analysis;
  if (series.sampleCount < 2) return [];
  const maxPoints = Math.max(2, Math.floor(input.maxPoints ?? MAX_SLIP_PATH_POINTS));
  const paths: SlipPath[] = [];
  for (const foot of FEET) {
    const contact = contacts.find(
      (interval) =>
        interval.foot === foot &&
        time >= interval.startTime - 1e-9 &&
        time <= interval.endTime + 1e-9,
    );
    if (contact === undefined) continue;
    const start = Math.max(0, contact.startIndex);
    const end = Math.min(series.sampleCount - 1, contact.endIndex);
    if (end <= start) continue;
    const footSeries = series.feet[foot];
    const solePoints = footSeries.solePoints;
    const pointCount = solePoints === undefined ? 1 : Math.max(1, footSeries.solePointCount ?? 1);
    const positions = solePoints ?? footSeries.position;
    const stride = solePoints === undefined ? 3 : pointCount * 3;
    const anchorPoint = lowestPointIndex(positions, pointCount, stride, start);
    const anchorSample = pointAt(positions, stride, start, anchorPoint);
    const anchorOffset = readOffset(offsetAtTime, series.times[start] ?? 0);
    const anchor: Vec3 = [
      anchorSample[0] + anchorOffset[0],
      anchorSample[1] + anchorOffset[1],
      anchorSample[2],
    ];
    const points: Vec3[] = [anchor];
    const times: number[] = [series.times[start] ?? 0];
    const cumulativeM: number[] = [0];
    const footPositions: Vec3[] = [footPositionAt(series, foot, start, anchorOffset)];
    const step = Math.max(1, Math.ceil((end - start) / maxPoints));
    let slipX = 0;
    let slipY = 0;
    let distance = 0;
    let previousOffset = anchorOffset;
    let previousIndex = start;
    for (let index = start + 1; index <= end; index += 1) {
      const sampleOffset = readOffset(offsetAtTime, series.times[index] ?? 0);
      const bodyX = sampleOffset[0] - previousOffset[0];
      const bodyY = sampleOffset[1] - previousOffset[1];
      let bestTravel = Number.POSITIVE_INFINITY;
      let bestDeltaX = 0;
      let bestDeltaY = 0;
      let found = false;
      for (let point = 0; point < pointCount; point += 1) {
        const current = pointAt(positions, stride, index, point);
        const previous = pointAt(positions, stride, previousIndex, point);
        const deltaX = current[0] - previous[0] + bodyX;
        const deltaY = current[1] - previous[1] + bodyY;
        if (!Number.isFinite(deltaX) || !Number.isFinite(deltaY)) continue;
        found = true;
        const travel = Math.hypot(deltaX, deltaY);
        if (travel < bestTravel) {
          bestTravel = travel;
          bestDeltaX = deltaX;
          bestDeltaY = deltaY;
        }
      }
      if (found && Number.isFinite(bestTravel)) {
        slipX += bestDeltaX;
        slipY += bestDeltaY;
        distance += bestTravel;
      }
      const isSample = (index - start) % step === 0 || index === end;
      if (isSample) {
        points.push([anchor[0] + slipX, anchor[1] + slipY, anchor[2]]);
        times.push(series.times[index] ?? 0);
        cumulativeM.push(distance);
        footPositions.push(footPositionAt(series, foot, index, sampleOffset));
      }
      previousOffset = sampleOffset;
      previousIndex = index;
    }
    if (points.length >= 2) {
      paths.push({ foot, points, times, cumulativeM, footPositions });
    }
  }
  return paths;
}

/** Interpolate one slip path at a playback time. */
export function slipLabelAtTime(path: SlipPath, time: number): SlipLabel {
  const count = path.times.length;
  let index = 0;
  if (count > 1) {
    while (index < count - 2 && (path.times[index + 1] ?? 0) < time) index += 1;
  }
  const before = Math.max(0, index);
  const after = Math.min(count - 1, before + 1);
  const beforeTime = path.times[before] ?? 0;
  const afterTime = path.times[after] ?? beforeTime;
  const span = afterTime - beforeTime;
  const ratio = span > 1e-9 ? Math.min(1, Math.max(0, (time - beforeTime) / span)) : 0;
  const beforeDistance = path.cumulativeM[before] ?? 0;
  const afterDistance = path.cumulativeM[after] ?? beforeDistance;
  const distance = beforeDistance + (afterDistance - beforeDistance) * ratio;
  const beforeFoot = path.footPositions[before] ?? [0, 0, 0];
  const afterFoot = path.footPositions[after] ?? beforeFoot;
  const position: Vec3 = [
    beforeFoot[0] + (afterFoot[0] - beforeFoot[0]) * ratio,
    beforeFoot[1] + (afterFoot[1] - beforeFoot[1]) * ratio,
    beforeFoot[2] + (afterFoot[2] - beforeFoot[2]) * ratio + 0.1,
  ];
  return { foot: path.foot, text: formatSlipDistance(distance), position, distanceM: distance };
}

/** Human-readable slip distance with a unit that matches its magnitude. */
export function formatSlipDistance(distanceM: number): string {
  if (!Number.isFinite(distanceM) || distanceM < 0) return t("viewport-slip-unavailable");
  if (distanceM < 0.01) {
    return t("viewport-slip-mm", { distance: (distanceM * 1000).toFixed(1) });
  }
  return t("viewport-slip-cm", { distance: (distanceM * 100).toFixed(1) });
}