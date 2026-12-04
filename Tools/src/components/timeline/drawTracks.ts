import type { TickMark, TimelineModel } from "../../core/timeline/timelineMath";
import { clampTime } from "../../core/timeline/timelineMath";
import type { LaneRect, TimelineLaneRects } from "./timelineLayout";
import type { TimelinePalette } from "./timelinePalette";

/**
 * Canvas painting for the mirrored rulers and the contact lanes.
 *
 * One canvas keeps lane drawing out of the React tree: clip and analysis changes redraw, playback
 * does not. Labels stay as DOM so the text renders crisp at every device pixel ratio.
 */

/** Maximum contact band thickness, CSS pixels. */
const BAND_MAX_HEIGHT = 22;

/** Minimum contact band thickness, CSS pixels. */
const BAND_MIN_HEIGHT = 6;

/** Everything one redraw needs. */
export interface DrawTracksInput {
  width: number;
  height: number;
  duration: number;
  model: TimelineModel;
  palette: TimelinePalette;
  lanes: TimelineLaneRects;
  ticks: readonly TickMark[];
}

/** Paint the ruler and the lanes. The context is expected to be scaled for the device pixel ratio. */
export function drawTracks(ctx: CanvasRenderingContext2D, input: DrawTracksInput): void {
  const painter: Painter = { ...input, ctx };
  ctx.clearRect(0, 0, Math.max(1, input.width), Math.max(1, input.height));
  if (!(input.width > 0) || !(input.height > 0)) return;

  // The empty state still shows row bands and the ruler baselines, so the docks keep their shape.
  paintLaneBackgrounds(painter);
  paintGrid(painter);
  paintRuler(painter, painter.lanes.ruler, "top");
  paintRuler(painter, painter.lanes.rulerBottom, "bottom");
  if (!(input.duration > 0)) return;

  paintContactLane(painter, "left");
  paintContactLane(painter, "right");
  paintClipEnd(painter);
}

interface Painter extends DrawTracksInput {
  ctx: CanvasRenderingContext2D;
}

/** Half-pixel offset so a one-pixel line stays sharp. */
function crisp(value: number): number {
  return Math.round(value) + 0.5;
}

/** X position of a time, CSS pixels. */
function xOf(painter: Painter, timeS: number): number {
  return (clampTime(timeS, painter.duration) / painter.duration) * painter.width;
}

function roundedRectPath(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  width: number,
  height: number,
  radius: number,
): void {
  const r = Math.max(0, Math.min(radius, width / 2, height / 2));
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.lineTo(x + width - r, y);
  ctx.arcTo(x + width, y, x + width, y + r, r);
  ctx.lineTo(x + width, y + height - r);
  ctx.arcTo(x + width, y + height, x + width - r, y + height, r);
  ctx.lineTo(x + r, y + height);
  ctx.arcTo(x, y + height, x, y + height - r, r);
  ctx.lineTo(x, y + r);
  ctx.arcTo(x, y, x + r, y, r);
  ctx.closePath();
}

function laneRows(painter: Painter): Array<{ rect: LaneRect; alpha: number }> {
  return [
    { rect: painter.lanes.left, alpha: 0.4 },
    { rect: painter.lanes.right, alpha: 0.4 },
  ];
}

/** Lane fills only; the row rules are DOM elements so they span the label column too. */
function paintLaneBackgrounds(painter: Painter): void {
  const { ctx, palette, width } = painter;
  const rows = laneRows(painter);
  ctx.save();
  ctx.fillStyle = palette.surface2;
  for (const row of rows) {
    if (row.rect.height <= 0) continue;
    ctx.globalAlpha = row.alpha;
    ctx.fillRect(0, row.rect.top, width, row.rect.height);
  }
  ctx.restore();
}

function paintGrid(painter: Painter): void {
  const { ctx, palette, lanes, ticks, width } = painter;
  const top = lanes.ruler.top + lanes.ruler.height;
  const bottom = lanes.rulerBottom.top;
  ctx.save();
  ctx.strokeStyle = palette.line;
  ctx.globalAlpha = 0.55;
  ctx.lineWidth = 1;
  for (const tick of ticks) {
    if (!tick.major) continue;
    const x = crisp(tick.ratio * width);
    ctx.beginPath();
    ctx.moveTo(x, top);
    ctx.lineTo(x, bottom);
    ctx.stroke();
  }
  ctx.restore();
}

/** Ticks that touch the row rule at the ruler boundary; the rule itself is a DOM element. */
function paintRuler(painter: Painter, rect: LaneRect, edge: "top" | "bottom"): void {
  const { ctx, palette, ticks, width } = painter;
  const baseline = edge === "top" ? rect.top + rect.height : rect.top;
  // Top ticks run upward into the band; bottom ticks run downward, so the two rulers mirror.
  const direction = edge === "top" ? -1 : 1;
  ctx.save();
  for (const tick of ticks) {
    const x = crisp(tick.ratio * width);
    const length = tick.major ? 7 : 3;
    ctx.beginPath();
    ctx.lineWidth = 1;
    ctx.strokeStyle = tick.major ? palette.lineStrong : palette.line;
    ctx.globalAlpha = tick.major ? 1 : 0.9;
    ctx.moveTo(x, baseline);
    ctx.lineTo(x, baseline + direction * length);
    ctx.stroke();
  }
  ctx.restore();
}

/** One solid bar per contact interval, centered in its foot lane. */
function paintContactLane(painter: Painter, foot: "left" | "right"): void {
  const { ctx, palette, model } = painter;
  const lane = foot === "left" ? painter.lanes.left : painter.lanes.right;
  if (lane.height <= 0) return;
  const color = foot === "left" ? palette.left : palette.right;
  const bandHeight = Math.max(BAND_MIN_HEIGHT, Math.min(BAND_MAX_HEIGHT, lane.height - 10));
  const bandTop = lane.top + (lane.height - bandHeight) / 2;

  ctx.save();
  ctx.fillStyle = color;
  ctx.globalAlpha = model.stale ? 0.4 : 0.85;
  for (const band of model.bands) {
    if (band.foot !== foot) continue;
    const from = xOf(painter, band.startS);
    const to = xOf(painter, band.endS);
    const x = Math.min(from, to);
    const bandWidth = Math.max(2, Math.abs(to - from));
    roundedRectPath(ctx, x, bandTop, bandWidth, bandHeight, 2);
    ctx.fill();
    if (band.loopWrapGroup !== undefined) {
      // A loop-wrapped stance has no real start or end at the clip edge. Draw a bright seam cap
      // on the boundary side so the two edge fragments read as one continued contact.
      ctx.globalAlpha = 0.98;
      ctx.fillRect(x, bandTop, bandWidth, 2);
      const edgeX = band.wrapContinuation === true ? 0 : Math.max(0, painter.width - 2);
      ctx.fillRect(edgeX, bandTop, 2, bandHeight);
    }
  }
  ctx.restore();
}

function paintClipEnd(painter: Painter): void {
  const { ctx, palette, lanes, width, height } = painter;
  ctx.save();
  ctx.strokeStyle = palette.lineStrong;
  ctx.globalAlpha = 0.9;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(crisp(width - 1), lanes.ruler.top);
  ctx.lineTo(crisp(width - 1), height);
  ctx.stroke();
  ctx.restore();
}
