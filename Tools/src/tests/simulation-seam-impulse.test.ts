import { describe, expect, it } from "vitest";
import { buildPreviewDriveTrack } from "../core/simulation/drivePreview";
import { createDefaultSoleReport } from "../state/defaults";
import type { AnalysisResult } from "../types/analysis";
import type { BindingMeasure, ContactSegment } from "../types/profile";
import { makeInterval, makeLoopClassification, makeMetrics, makeSeries } from "./analysis-fixtures";

const MASS_KG = 80;
const TICK_RATE_HZ = 60;

const WALK_BINDING: BindingMeasure = {
  patternRegime: "walk",
  strideM: 1.4,
  cadenceMaxHz: 1.35,
  stanceWindowS: 0.62,
  solePointCount: 4,
  contactIndices: { left: [0], right: [0] },
};

/** One uniform row; only the forward component is authored. */
function makeRow(part: "left" | "right", forward: number): ContactSegment {
  return {
    id: part,
    part,
    contactIndex: 0,
    onset: 0,
    impulse: [forward, 0, 0],
    friction: 0.9,
    shape: [1],
  };
}

/**
 * One-second loop: the left stance lies inside the cycle and the right stance wraps the seam.
 *
 * The right foot is loaded at time zero and stays loaded past the clip end, so its two fragments
 * arrive as one wrapped stance. That is the case a replay must not count twice.
 */
function makeWrappedLoop(): AnalysisResult {
  const sampleCount = 101;
  return {
    clipName: "Walk_Fwd_Loop",
    clipRole: "walk",
    loop: makeLoopClassification(),
    status: "ok",
    metrics: makeMetrics({ durationS: 1, sampleCount, effectiveSampleRateHz: 100 }),
    readouts: [],
    series: makeSeries(sampleCount, 100),
    contacts: [
      makeInterval("left", 0, 0.4, 0, 40),
      makeInterval("right", 0.8, 1, 80, 100, { loopWrapGroup: "right-0" }),
      makeInterval("right", 0, 0.2, 0, 20, { loopWrapGroup: "right-0", loopWrapContinuation: true }),
    ],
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

function buildCycleTrack(left: number, right: number): NonNullable<ReturnType<typeof buildPreviewDriveTrack>> {
  const track = buildPreviewDriveTrack({
    analysis: makeWrappedLoop(),
    animation: {
      id: "a",
      animId: "Walk_Fwd_Loop",
      role: "walk",
      contacts: [makeRow("left", left), makeRow("right", right)],
      binding: WALK_BINDING,
      note: "",
    },
    mass: MASS_KG,
    tickRateHz: TICK_RATE_HZ,
    initialVelocity: [1, 0],
  });
  if (track === null) throw new Error("the wrapped loop produced no track");
  return track;
}

describe("CBL preview seam accounting", () => {
  it("delivers a stance that wraps the loop seam once per cycle", () => {
    // Each row is delivered exactly once, so a balanced pair holds the start speed.
    const track = buildCycleTrack(-10, 10);
    expect(track.finalVelocity[0]).toBeCloseTo(1, 6);
    expect(track.finalVelocity[1]).toBeCloseTo(0, 6);
  });

  it("keeps the cycle net equal to the sum of the rows", () => {
    // -10 + 6 N s on 80 kg is -0.05 m/s over the cycle; a doubled wrapped stance would land at
    // 6 * (1 + 0.5) - 10 = -1 N s instead.
    const track = buildCycleTrack(-10, 6);
    expect(track.finalVelocity[0]).toBeCloseTo(1 - 4 / MASS_KG, 6);
  });
});
