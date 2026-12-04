import { describe, expect, it } from "vitest";
import type { AnalysisResult } from "../types/analysis";
import { buildSoleTrack, measureSoleSlip, sampleSoleTrack } from "../core/generate/soleTrack";
import { makeInterval, makeLoopClassification, makeMetrics, makeSeries } from "./analysis-fixtures";
import { createDefaultSoleReport } from "../state/defaults";

/** Minimal analysis whose feet carry one sole point each and a written contact pattern. */
function makeTrackAnalysis(input: {
  durationS: number;
  sampleRate?: number;
  loop?: boolean;
  contacts: AnalysisResult["contacts"];
  /** Model-space x of one sole point at a clip time. */
  leftPath?: (timeS: number) => number;
  rightPath?: (timeS: number) => number;
}): AnalysisResult {
  const sampleRate = input.sampleRate ?? 100;
  const sampleCount = Math.round(input.durationS * sampleRate) + 1;
  const series = makeSeries(sampleCount, sampleRate);
  for (const foot of ["left", "right"] as const) {
    const path = foot === "left" ? input.leftPath : input.rightPath;
    series.feet[foot].solePoints = new Float32Array(sampleCount * 3);
    series.feet[foot].solePointCount = 1;
    for (let index = 0; index < sampleCount; index += 1) {
      const time = series.times[index] ?? 0;
      const x = path === undefined ? 0 : path(time);
      series.feet[foot].solePoints[index * 3] = x;
      series.feet[foot].position[index * 3] = x;
    }
  }
  for (const contact of input.contacts) {
    for (let index = contact.startIndex; index <= contact.endIndex; index += 1) {
      series.feet[contact.foot].contact[index] = 1;
    }
  }
  return {
    clipName: "Track_Fixture",
    clipRole: "walk",
    loop: makeLoopClassification({ mode: input.loop === true ? "loop" : "once" }),
    status: "ok",
    metrics: makeMetrics({ durationS: input.durationS, sampleCount, effectiveSampleRateHz: sampleRate }),
    readouts: [],
    series,
    contacts: input.contacts,
    events: [],
    warnings: [],
    confidence: { level: "high", reasons: [] },
    missingBones: [],
    sole: createDefaultSoleReport(),
    rootMotionDetected: "in-place",
    groundVelocity: null,
    timings: { samplingMs: 0, processingMs: 0, totalMs: 0, sampledFrames: sampleCount, usedWorker: false },
    algorithmVersion: "test",
    settingsHash: "test",
  };
}

/** Mean body velocity of a track. */
function meanVelocity(track: { vx: Float64Array; vy: Float64Array; sampleCount: number }): [number, number] {
  let x = 0;
  let y = 0;
  for (let index = 0; index < track.sampleCount; index += 1) {
    x += track.vx[index] ?? 0;
    y += track.vy[index] ?? 0;
  }
  return [x / track.sampleCount, y / track.sampleCount];
}

describe("sole track", () => {
  it("follows a planted sole at the speed its ground point retreats", () => {
    // The foot slides backward one metre per second in model space, so the body must move
    // forward one metre per second to keep it planted.
    const analysis = makeTrackAnalysis({
      durationS: 1,
      loop: true,
      contacts: [makeInterval("left", 0, 1, 0, 100)],
      leftPath: (time) => -time,
    });
    const track = buildSoleTrack({ analysis, initialVelocity: [1, 0] });
    expect(track).not.toBeNull();
    if (track === null) return;
    const [vx, vy] = meanVelocity(track);
    expect(vx).toBeCloseTo(1, 2);
    expect(Math.abs(vy)).toBeLessThan(1e-3);
    expect(track.soleSlipM[0] ?? 1).toBeLessThan(0.002);
    expect(track.cycleDisplacement[0]).toBeCloseTo(1, 2);
  });

  it("splits a double support between both feet and reports the residual", () => {
    const analysis = makeTrackAnalysis({
      durationS: 0.5,
      loop: true,
      contacts: [makeInterval("left", 0, 0.5, 0, 50), makeInterval("right", 0, 0.5, 0, 50)],
      leftPath: (time) => -time,
      rightPath: (time) => -1.4 * time,
    });
    const track = buildSoleTrack({ analysis, initialVelocity: [1.2, 0] });
    expect(track).not.toBeNull();
    if (track === null) return;
    const [vx] = meanVelocity(track);
    // The shared fit is the weighted mean of the two demands.
    expect(vx).toBeCloseTo(1.2, 2);
    const slips = measureSoleSlip(analysis, (time) => sampleSoleTrack(track, time));
    expect(slips).toHaveLength(2);
    for (const slip of slips) {
      expect(slip.slipM).toBeGreaterThan(0.005);
      expect(slip.peakM).toBeLessThan(0.01);
    }
  });

  it("closes a loop seam without a velocity jump", () => {
    const analysis = makeTrackAnalysis({
      durationS: 1,
      loop: true,
      // The stance wraps the seam, so the same plant carries the tail and the head.
      contacts: [
        makeInterval("left", 0, 0.2, 0, 20, { loopWrapGroup: "g", loopWrapContinuation: true }),
        makeInterval("left", 0.8, 1, 80, 100, { loopWrapGroup: "g" }),
      ],
      leftPath: (time) => -time,
    });
    const track = buildSoleTrack({ analysis, initialVelocity: [1, 0] });
    expect(track).not.toBeNull();
    if (track === null) return;
    const seam = (track.vx[0] ?? 0) - (track.vx[track.sampleCount - 1] ?? 0);
    expect(Math.abs(seam)).toBeLessThan(0.02);
    expect(track.cycleDisplacement[0]).toBeCloseTo(1, 2);
    expect(Math.max(...track.soleSlipM)).toBeLessThan(0.01);
  });

  it("holds the body speed through flight instead of accelerating in the air", () => {
    const analysis = makeTrackAnalysis({
      durationS: 0.6,
      loop: true,
      contacts: [makeInterval("left", 0, 0.2, 0, 20), makeInterval("right", 0.4, 0.6, 40, 60)],
      leftPath: (time) => -time,
      rightPath: (time) => -time,
    });
    const track = buildSoleTrack({ analysis, initialVelocity: [1, 0] });
    expect(track).not.toBeNull();
    if (track === null) return;
    let largestAcceleration = 0;
    for (let index = 20; index <= 40; index += 1) {
      largestAcceleration = Math.max(largestAcceleration, Math.abs(track.ax[index] ?? 0));
    }
    expect(largestAcceleration).toBeLessThan(0.5);
  });
});
