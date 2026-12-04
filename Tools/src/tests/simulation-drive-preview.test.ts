import { describe, expect, it } from "vitest";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { buildPreviewDriveTrack, samplePreviewDrive } from "../core/simulation/drivePreview";
import type { AnalysisResult } from "../types/analysis";
import type { BindingMeasure } from "../types/profile";
import { createDefaultSoleReport } from "../state/defaults";
import { makeInterval, makeLoopClassification, makeMetrics, makeSeries } from "./analysis-fixtures";

const WALK_BINDING: BindingMeasure = {
  patternRegime: "walk",
  strideM: 1.4,
  cadenceMaxHz: 1.35,
  stanceWindowS: 0.62,
  solePointCount: 4,
  contactIndices: { left: [], right: [] },
};

function makeAnalysis(overrides: Partial<AnalysisResult> = {}): AnalysisResult {
  return {
    clipName: "Walk_Fwd_Loop",
    clipRole: "walk",
    loop: makeLoopClassification(),
    status: "ok",
    metrics: makeMetrics({ durationS: 1, sampleCount: 101, effectiveSampleRateHz: 100 }),
    readouts: [],
    series: makeSeries(101, 100),
    contacts: [],
    events: [],
    warnings: [],
    confidence: { level: "high", reasons: [] },
    missingBones: [],
    sole: createDefaultSoleReport(),
    rootMotionDetected: "in-place",
    groundVelocity: null,
    timings: { samplingMs: 0, processingMs: 0, totalMs: 0, sampledFrames: 101, usedWorker: false },
    algorithmVersion: "test",
    settingsHash: "test",
    ...overrides,
  };
}

function generatedWalk(): { analysis: AnalysisResult; animation: ReturnType<typeof buildAutoParameters> } {
  const analysis = makeAnalysis({
    contacts: [
      makeInterval("left", 0, 0.4, 0, 40),
      makeInterval("right", 0.5, 0.9, 50, 90),
    ],
  });
  const left = analysis.series.feet.left.position;
  const right = analysis.series.feet.right.position;
  for (let index = 0; index <= 40; index += 1) left[index * 3] = -index / 100;
  for (let index = 50; index <= 90; index += 1) right[index * 3] = -(index - 50) / 100;
  const generated = buildAutoParameters({
    analysis,
    role: "walk",
    mass: 80,
    fallback: WALK_BINDING,
    direction: [1, 0],
  });
  return { analysis, animation: generated };
}

describe("CBL preview drive simulation", () => {
  it("builds a continuous track from the generated rows", () => {
    const { analysis, animation } = generatedWalk();
    expect(animation.contacts).toHaveLength(2);
    for (const contact of animation.contacts) {
      expect(contact.shape.length).toBeGreaterThanOrEqual(1);
      expect(contact.shape.at(-1) ?? 0).toBeGreaterThan(0);
    }
    const track = buildPreviewDriveTrack({
      analysis,
      animation: {
        id: "a",
        animId: "Walk_Fwd_Loop",
        role: "walk",
        contacts: animation.contacts,
        binding: animation.binding,
        note: "",
      },
      mass: 80,
      tickRateHz: 60,
      periodic: true,
    });
    expect(track).not.toBeNull();
    if (track === null) return;
    expect(track.durationS).toBeGreaterThan(0);
    expect(samplePreviewDrive(track, track.durationS * 0.5)).not.toBeNull();
  });

  it("keeps a reverse-lobed shape continuous", () => {
    const { analysis, animation } = generatedWalk();
    const rows = animation.contacts.map((contact) => ({
      ...contact,
      shape: [-0.1786, -0.3571, -0.4615, -0.2692, -0.0769, 0.1154, 0.3077, 0.5],
    }));
    const track = buildPreviewDriveTrack({
      analysis,
      animation: {
        id: "a",
        animId: "Walk_Fwd_Loop",
        role: "walk",
        contacts: rows,
        binding: animation.binding,
        note: "",
      },
      mass: 80,
      tickRateHz: 60,
    });
    expect(track).not.toBeNull();
    if (track === null) return;
    for (const fraction of [0, 0.25, 0.5, 0.75, 1]) {
      const sample = samplePreviewDrive(track, track.durationS * fraction);
      expect(sample).not.toBeNull();
      if (sample !== null) expect(Number.isFinite(sample.velocity[0])).toBe(true);
    }
  });
});
