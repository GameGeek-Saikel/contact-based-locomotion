/**
 * Vertical layout of the timeline.
 *
 * The labels column is a CSS grid and the lanes are painted on one canvas, so both read the same
 * row heights from here. Changing a constant keeps them aligned. The ruler repeats at the top and
 * the bottom; the lanes sit between the two rulers without gaps, so one horizontal rule marks each
 * row boundary across the label column and the tracks.
 */

/** Ruler row height, CSS pixels. */
export const TIMELINE_RULER_HEIGHT = 22;

/** Data lanes, top to bottom. */
export const TIMELINE_LANE_KEYS = ["left", "right"] as const;

/** Data lane key. */
export type TimelineLaneKey = (typeof TIMELINE_LANE_KEYS)[number];

/** One horizontal row, CSS pixels from the top of the tracks column. */
export interface LaneRect {
  top: number;
  height: number;
}

/** Row rectangles for both rulers and the two contact lanes. */
export type TimelineLaneRects = Record<TimelineLaneKey, LaneRect> & {
  ruler: LaneRect;
  rulerBottom: LaneRect;
};

/**
 * Compute row rectangles for a tracks column of the given height.
 *
 * The remaining pixels after the two rulers are shared equally by the lanes, which matches the
 * CSS grid used by the labels column. Rows touch, so a single rule serves as their shared border.
 */
export function computeLaneRects(height: number): TimelineLaneRects {
  const safeHeight = Number.isFinite(height) && height > 0 ? height : 0;
  const laneCount = TIMELINE_LANE_KEYS.length;
  const laneHeight = Math.max(0, (safeHeight - TIMELINE_RULER_HEIGHT * 2) / laneCount);
  const laneTop = (index: number): LaneRect => ({
    top: TIMELINE_RULER_HEIGHT + index * laneHeight,
    height: laneHeight,
  });
  return {
    ruler: { top: 0, height: TIMELINE_RULER_HEIGHT },
    left: laneTop(0),
    right: laneTop(1),
    rulerBottom: { top: TIMELINE_RULER_HEIGHT + laneHeight * laneCount, height: TIMELINE_RULER_HEIGHT },
  };
}
