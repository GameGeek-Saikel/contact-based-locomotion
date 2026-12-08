// Merged Studio tests: simulation-demo-replay, simulation-drive-preview, simulation-foot-lock, simulation-loop-offset, simulation-preview-motion, simulation-seam-impulse.

import { describe, expect, it } from "vitest";
import { disposeObject3D } from "../core/assets/dispose";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { createBinding } from "../core/profile/defaults";
import { inferClipRole } from "../core/animation/clipSelection";
import { buildPreviewDriveTrack, buildReferenceBodyTrack, samplePreviewDrive } from "../core/simulation/drivePreview";
import { analyzeDemo, describeDemo, loadDemoBundle } from "./demo-fixture";
import type { AnalysisResult } from "../types/analysis";
import type { BindingMeasure, ContactSegment } from "../types/profile";
import { createDefaultSoleReport } from "../state/defaults";
import { makeInterval, makeLoopClassification, makeMetrics, makeSeries } from "./analysis-fixtures";
import { resolvePreviewMotion } from "../core/simulation/previewMotion";

// ---- simulation-demo-replay ----
{
describeDemo("demo CBL replay smoke", () => {
  it("generates rows and a finite preview track for the demo loops", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const clip of ["Walk_Fwd_Loop", "Jog_Fwd_Loop", "Walk_Bwd_Loop"] as const) {
        const role = inferClipRole(clip);
        const analysis = await analyzeDemo(asset, clip);
        const generated = buildAutoParameters({
          analysis,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        expect(generated.contacts.length, clip).toBeGreaterThan(0);
        const track = buildPreviewDriveTrack({
          analysis,
          animation: {
            id: "a",
            animId: clip,
            role,
            contacts: generated.contacts,
            binding: generated.binding,
            note: "",
          },
          mass: 80,
          tickRateHz: 60,
          periodic: true,
        });
        expect(track, clip).not.toBeNull();
        if (track === null) continue;
        expect(track.durationS, clip).toBeGreaterThan(0);
        expect(Number.isFinite(track.initialVelocity[0]), clip).toBe(true);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
}

// ---- simulation-drive-preview ----
{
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
}

// ---- simulation-foot-lock ----
{
describeDemo("generated rows keep the preview finite", () => {
  it("builds signed rows and a track for the backward and lateral loops", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const clip of ["Walk_Bwd_Loop", "Jog_Left_Loop"] as const) {
        const role = inferClipRole(clip);
        const analysis = await analyzeDemo(asset, clip);
        const generated = buildAutoParameters({
          analysis,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        expect(generated.contacts.length, clip).toBeGreaterThan(0);
        for (const contact of generated.contacts) {
          expect(contact.shape.length, clip).toBeGreaterThanOrEqual(1);
          expect(contact.shape.at(-1) ?? 0, clip).toBeGreaterThan(0);
        }
        const track = buildPreviewDriveTrack({
          analysis,
          animation: {
            id: "a",
            animId: clip,
            role,
            contacts: generated.contacts,
            binding: generated.binding,
            note: "",
          },
          mass: 80,
          tickRateHz: 60,
          periodic: true,
        });
        expect(track, clip).not.toBeNull();
        if (track === null) continue;
        expect(Number.isFinite(track.finalVelocity[0]), clip).toBe(true);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
}

// ---- simulation-loop-offset ----
{
describeDemo("loop preview offset smoke", () => {
  it("builds a reference and a track for the backward and lateral loops", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const clip of ["Walk_Bwd_Loop", "Jog_Left_Loop", "Jog_Right_Loop"] as const) {
        const role = inferClipRole(clip);
        const analysis = await analyzeDemo(asset, clip);
        const generated = buildAutoParameters({
          analysis,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        const reference = buildReferenceBodyTrack(analysis);
        const track = buildPreviewDriveTrack({
          analysis,
          animation: {
            id: "animation",
            animId: clip,
            role,
            contacts: generated.contacts,
            binding: generated.binding,
            note: "",
          },
          mass: 80,
          tickRateHz: 60,
          periodic: true,
        });
        expect(reference, clip).not.toBeNull();
        expect(track, clip).not.toBeNull();
        if (track === null) continue;
        expect(track.durationS, clip).toBeGreaterThan(0);
        expect(Number.isFinite(track.cycleDisplacement[0]), clip).toBe(true);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
}

// ---- simulation-preview-motion ----
{
describe("CBL preview motion source", () => {
  it("drives the character from the replay", () => {
    const motion = resolvePreviewMotion({ driveOffset: [1.2, -0.3] });
    expect(motion.worldOffset).toEqual([1.2, -0.3]);
    expect(motion.source).toBe("drive");
  });

  it("keeps the holder at the origin when no replay exists", () => {
    const motion = resolvePreviewMotion({ driveOffset: null });
    expect(motion.worldOffset).toEqual([0, 0]);
    expect(motion.source).toBe("none");
  });
});
}

// ---- simulation-seam-impulse ----
{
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
}
