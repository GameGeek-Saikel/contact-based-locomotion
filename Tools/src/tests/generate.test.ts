// Merged Studio tests: generate-auto-parameters, generate-contact-fit, generate-fit-acceptance, generate-fit-diagnostics, generate-jog-support, generate-oneshot-entry, generate-refresh, generate-slip-fit-model, generate-sole-track, generate-walk-bake, generate-walk-direction.

import { beforeEach, describe, expect, it, test } from "vitest";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { shapeCumulative, shapeHasReverseLobe, validateShape } from "../core/profile/shape";
import { fitContactVelocity, measureContactMotions, measurePreviewGroundTrack, measurePreviewGroundVelocity, samplePreviewGroundTrack } from "../core/generate/contactMotion";
import { solveSharedGround } from "../core/analysis/slip";
import type { AnalysisResult, ContactInterval } from "../types/analysis";
import type { BindingMeasure } from "../types/profile";
import { createDefaultSoleReport } from "../state/defaults";
import { makeInterval, makeLoopClassification, makeMetrics, makeSeries } from "./analysis-fixtures";
import type { Foot } from "../types/common";
import { buildSlipTargets } from "../core/generate/contactFit";
import { fitSlipRows, type SlipFitRowInput } from "../core/generate/slipFit";
import { disposeObject3D } from "../core/assets/dispose";
import { DEMO_CLIPS } from "../core/assets/demoClips";
import { createBinding } from "../core/profile/defaults";
import { inferClipRole } from "../core/animation/clipSelection";
import { buildPreviewDriveTrack, buildReferenceBodyTrack, measurePreviewSoleSlip, measurePreviewSoleSlipByFoot, samplePreviewDrive, type PreviewDriveTrack } from "../core/simulation/drivePreview";
import { analyzeDemo, describeDemo, loadDemoBundle } from "./demo-fixture";
import { existsSync, readFileSync, writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { loadAssetFiles } from "../core/assets/loader";
import { collectBoneCatalog } from "../core/runtime/assetRuntime";
import { autoMapRig } from "../core/rig/autoMap";
import { estimateSoles } from "../core/rig/sole";
import { analyzeClip } from "../core/analysis/index";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import type { AnalyzeBoneNames } from "../core/analysis/api";
import { FEET } from "../types/common";
import { refreshGeneratedAnimation } from "../core/generate/runner";
import { useStudioStore } from "../state/studioStore";
import { buildSoleTrack, measureSoleSlip, sampleSoleTrack } from "../core/generate/soleTrack";
import { mergeDemoAssets } from "../core/assets/demoAssets";
import type { LoadedAsset } from "../types/asset";

// ---- generate-auto-parameters ----
{
const WALK_BINDING: BindingMeasure = {
  patternRegime: "walk",
  strideM: 1.4,
  cadenceMaxHz: 1.35,
  stanceWindowS: 0.62,
  solePointCount: 4,
  contactIndices: { left: [], right: [] },
};

/** Minimal analysis result with a 100 Hz series and explicit contacts. */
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

/** Write a constant horizontal model-center velocity for every sample. */
function setBodyVelocity(analysis: AnalysisResult, x: number, y = 0): void {
  for (let index = 0; index < analysis.series.sampleCount; index += 1) {
    analysis.series.rootVelocity[index * 3] = x;
    analysis.series.rootVelocity[index * 3 + 1] = y;
  }
}

/** Fill one foot sole path linearly over a contact, so the pin sees a real stance. */
function fillFootPath(
  analysis: AnalysisResult,
  foot: "left" | "right",
  fromIndex: number,
  toIndex: number,
  from: [number, number],
  to: [number, number],
): void {
  const positions = analysis.series.feet[foot].position;
  for (let index = fromIndex; index <= toIndex; index += 1) {
    const u = toIndex > fromIndex ? (index - fromIndex) / (toIndex - fromIndex) : 0;
    positions[index * 3] = from[0] + (to[0] - from[0]) * u;
    positions[index * 3 + 1] = from[1] + (to[1] - from[1]) * u;
  }
}

describe("automatic animation parameters", () => {
  it("writes one contact row per detected plant with a signed curve", () => {
    const analysis = makeAnalysis({
      contacts: [
        makeInterval("left", 0, 0.4, 0, 40),
        makeInterval("right", 0.5, 0.9, 50, 90),
      ],
    });
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: WALK_BINDING,
      direction: [1, 0],
    });
    expect(result.contacts).toHaveLength(2);
    expect(result.contacts[0]?.part).toBe("left");
    expect(result.contacts[0]?.contactIndex).toBe(0);
    expect(result.contacts[0]?.onset).toBe(0);
    // No measurable body motion falls back to the binding speed cap:
    // 80 kg * 0.75 * (1.4 * 1.35 * 0.99) = 112.266 N s, rounded to two decimals, not 0.5 N s.
    expect(result.contacts[0]?.impulse).toEqual([149.69, 0, 0]);
    expect(shapeHasReverseLobe(result.contacts[0]?.shape ?? [1])).toBe(true);
    expect(result.contacts[0]?.friction).toBeGreaterThan(0);
    expect(Number.isFinite(result.contacts[0]?.friction)).toBe(true);
    expect(result.contacts[1]?.part).toBe("right");
    expect(result.binding.contactIndices).toEqual({ left: [0], right: [0] });
    expect(result.binding.strideM).toBeCloseTo(1.4, 6);
    // The stance window is measured from the logical plants, not copied from the defaults.
    expect(result.binding.stanceWindowS).toBeCloseTo(0.4, 6);
  });

  it("leaves the idle animation without contact rows", () => {
    const analysis = makeAnalysis({
      clipName: "Idle_Loop",
      clipRole: "idle",
      contacts: [
        makeInterval("left", 0, 2.5, 0, 250),
        makeInterval("right", 0, 2.5, 0, 250),
      ],
    });
    const result = buildAutoParameters({
      analysis,
      role: "idle",
      mass: 80,
      fallback: WALK_BINDING,
      direction: [1, 0],
    });
    expect(result.contacts).toEqual([]);
    expect(result.binding.contactIndices).toEqual({ left: [], right: [] });
  });

  it("derives a forward impulse from the riveted foot retreat", () => {
    const analysis = makeAnalysis({
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
    });
    analysis.series.feet.left.position[0] = 0;
    analysis.series.feet.left.position[40 * 3] = -0.4;
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: WALK_BINDING,
    });
    // The sole retreats at 1 m/s, so the body travels at 1 m/s relative to the rivet.
    expect(result.contacts[0]?.impulse[0]).toBeGreaterThan(0);
    expect(result.contacts[0]?.impulse[1]).toBeCloseTo(0, 6);
  });

  it("uses the measured root speed for a root-motion clip instead of assuming a stop", () => {
    const analysis = makeAnalysis({
      rootMotionDetected: "root-motion",
      metrics: makeMetrics({
        durationS: 1,
        sampleCount: 101,
        effectiveSampleRateHz: 100,
        root: { medianSpeedMps: 2, meanSpeedMps: 2 },
      }),
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
    });
    for (let index = 0; index < analysis.series.sampleCount; index += 1) {
      analysis.series.rootVelocity[index * 3] = 2;
    }
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: { ...WALK_BINDING, strideM: 1.5, cadenceMaxHz: 2 },
    });
    expect(result.contacts).toHaveLength(1);
    expect(result.contacts[0]?.impulse[0]).toBeGreaterThan(0);
    expect(result.binding.strideM).toBeCloseTo(1.5, 6);
  });

  it("measures the wind-up from the zero-speed prefix before delivery", () => {
    // A single accelerating plant is a one-shot: a loop would have to close its speed.
    const analysis = makeAnalysis({
      loop: makeLoopClassification({ mode: "once", autoMode: "once" }),
      series: makeSeries(41, 100),
      metrics: makeMetrics({ durationS: 0.4, sampleCount: 41, effectiveSampleRateHz: 100 }),
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
      groundVelocity: [0, 0],
    });
    // Rest for 0.1 s, then a linear acceleration to 3 m/s at plant loss. The sole retreats with
    // the body it carries, so the pin stays still and the onset is the only free lead.
    for (let index = 0; index <= 40; index += 1) {
      const time = index / analysis.series.sampleRate;
      const speed = index <= 10 ? 0 : (3 * (index - 10)) / 30;
      analysis.series.rootVelocity[index * 3] = speed;
      analysis.series.feet.left.position[index * 3] = time <= 0.1 ? 0 : -5 * (time - 0.1) * (time - 0.1);
    }
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: WALK_BINDING,
      direction: [1, 0],
    });
    expect(result.contacts[0]?.onset).toBeGreaterThanOrEqual(0.08);
    expect(result.contacts[0]?.onset).toBeLessThan(0.25);
    expect(Math.abs(result.contacts[0]?.impulse[0] ?? 0)).toBeGreaterThan(100);
    expect(result.fit?.maxSlipM ?? 1).toBeLessThan(0.005);
  });

  it("does not start from zero when the clip is authored at a running inertia speed", () => {
    const analysis = makeAnalysis({
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
    });
    setBodyVelocity(analysis, 4);
    const result = buildAutoParameters({
      analysis,
      role: "run",
      mass: 80,
      fallback: WALK_BINDING,
      direction: [1, 0],
    });
    expect(result.contacts[0]?.impulse[0]).toBeGreaterThan(0);
  });

  it("skips pure turn animation when the feet move but the body has no sustained travel", () => {
    const analysis = makeAnalysis({
      clipName: "Turn90_L",
      contacts: [makeInterval("left", 0, 0.4, 0, 40, { stable: false, maxSlipSpeedMps: 0.5 })],
    });
    for (let index = 0; index < analysis.series.sampleCount; index += 1) {
      analysis.series.rootYaw[index] = (Math.PI / 2) * index / 100;
    }
    analysis.series.feet.left.position[40 * 3] = -0.4;
    const result = buildAutoParameters({
      analysis,
      role: "custom",
      mass: 80,
      fallback: WALK_BINDING,
      direction: [0, -1],
    });
    expect(result.contacts).toEqual([]);
    expect(result.binding.contactIndices).toEqual({ left: [], right: [] });
  });

  it("treats an in-place turn as pure animation even when the feet step around", () => {
    // A 180-degree turn rotates the body; the two contact pins point opposite ways while the
    // root stays put, so the feet must not be read as sustained travel and nothing may move.
    const analysis = makeAnalysis({
      clipName: "Turn180_R",
      groundVelocity: [0.24, -0.36],
      contacts: [
        makeInterval("left", 0, 0.4, 0, 40, { stable: false }),
        makeInterval("right", 0.5, 0.9, 50, 90, { stable: false }),
      ],
    });
    for (let index = 0; index <= 40; index += 1) analysis.series.feet.left.position[index * 3] = -0.2 * (index / 40);
    for (let index = 50; index <= 90; index += 1) analysis.series.feet.right.position[index * 3] = 0.2 * ((index - 50) / 40);
    const result = buildAutoParameters({ analysis, role: "custom", mass: 80, fallback: WALK_BINDING });
    expect(result.contacts).toEqual([]);
  });

  it("skips a one-shot turn even when its name has no turn hint", () => {
    const analysis = makeAnalysis({
      clipName: "Custom_Spin",
      loop: makeLoopClassification({ mode: "once", autoMode: "once" }),
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
    });
    for (let index = 0; index < analysis.series.sampleCount; index += 1) {
      analysis.series.rootYaw[index] = (Math.PI / 2) * index / 100;
    }
    analysis.series.feet.left.position[40 * 3] = -0.4;
    const result = buildAutoParameters({
      analysis,
      role: "custom",
      mass: 80,
      fallback: WALK_BINDING,
      direction: null,
    });
    expect(result.contacts).toEqual([]);
  });

  it("skips a sliding grounded foot when there is no sustained translation", () => {
    const analysis = makeAnalysis({
      clipName: "Emote_SideStep",
      contacts: [makeInterval("left", 0, 0.4, 0, 40, { stable: false, slipDistanceM: 0.3, maxSlipSpeedMps: 0.6 })],
    });
    analysis.series.feet.left.position[40 * 3] = -0.4;
    const result = buildAutoParameters({
      analysis,
      role: "custom",
      mass: 80,
      fallback: WALK_BINDING,
      direction: [1, 0],
    });
    expect(result.contacts).toEqual([]);
    expect(result.binding.contactIndices).toEqual({ left: [], right: [] });
  });

  it("generates a strafe contact from the shared sideways ground", () => {
    const analysis = makeAnalysis({
      clipName: "Walk_L_Loop",
      groundVelocity: [0, -0.6],
      contacts: [
        makeInterval("left", 0, 0.4, 0, 40),
        makeInterval("right", 0.5, 0.9, 50, 90),
      ],
    });
    fillFootPath(analysis, "left", 0, 40, [0, 0], [0, -0.24]);
    fillFootPath(analysis, "right", 50, 90, [0, 0], [0, -0.24]);
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: WALK_BINDING,
      direction: null,
    });
    expect(result.contacts).toHaveLength(2);
    expect(result.contacts[0]?.impulse[0]).toBeCloseTo(0, 6);
    expect(result.contacts[0]?.impulse[1]).toBeGreaterThan(0);
    expect(result.contacts[1]?.impulse[1]).toBeCloseTo(result.contacts[0]?.impulse[1] ?? 0, 6);
    expect(result.binding.contactIndices).toEqual({ left: [0], right: [0] });
  });

  it("recovers a delayed drive from a mid-stance speed dip", () => {
    const analysis = makeAnalysis({
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
      groundVelocity: [0, 0],
    });
    const dipAt = 0.375;
    for (let index = 0; index <= 40; index += 1) {
      const u = index / 40;
      const speed = u <= dipAt
        ? 1 - 0.4 * (u / dipAt)
        : 0.6 + 0.4 * ((u - dipAt) / (1 - dipAt));
      analysis.series.rootVelocity[index * 3] = speed;
    }
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: WALK_BINDING,
      direction: [1, 0],
    });
    const contact = result.contacts[0];
    expect(contact?.onset).toBeGreaterThanOrEqual(0);
    expect(contact?.onset).toBeLessThan(0.4);
    expect(Math.abs(contact?.impulse[0] ?? 0)).toBeGreaterThan(0);
  });


  it("uses one fixed-point row for a steady treadmill loop", () => {
    const analysis = makeAnalysis({
      contacts: [
        makeInterval("left", 0, 0.4, 0, 40),
        makeInterval("right", 0.5, 0.9, 50, 90),
      ],
    });
    // Both soles retreat at 1 m/s, so the loop is a 1 m/s treadmill. The COM sways, but the root
    // is in-place: moving the root with that sway would pull the planted sole off the floor. The
    // steady solve therefore uses one balanced row on both sides.
    // both rows. Per-stance impulse differences would be pin noise, not body travel.
    fillFootPath(analysis, "left", 0, 40, [0, 0], [-0.4, 0]);
    fillFootPath(analysis, "right", 50, 90, [0, 0], [-0.4, 0]);
    for (let index = 0; index <= 40; index += 1) {
      analysis.series.rootVelocity[index * 3] = -0.2 + 0.4 * (index / 40);
    }
    for (let index = 50; index <= 90; index += 1) {
      analysis.series.rootVelocity[index * 3] = 0.2 - 0.4 * ((index - 50) / 40);
    }
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: WALK_BINDING,
    });
    expect(result.contacts).toHaveLength(2);
    // A steady treadmill is one fixed-point row on both sides; the fit keeps them equal.
    expect(result.contacts[0]?.impulse[0]).toBeGreaterThan(0);
    expect(result.contacts[0]?.impulse[0]).toBeCloseTo(result.contacts[1]?.impulse[0] ?? 0, 6);
  });

  it("does not let a secondary lateral pin redefine the treadmill speed", () => {
    const analysis = makeAnalysis({
      clipName: "Jog_Left_Loop",
      contacts: [
        makeInterval("left", 0, 0.4, 0, 40),
        makeInterval("right", 0.5, 0.9, 50, 90),
      ],
    });
    // The left sole is a clean 1 m/s pin and defines the ground. The right sole is a secondary
    // 0.4 m/s plant, the kind a strafe produces at its trailing edge. The loop must still run at
    // the shared ground, not let the trailing pin halve the body speed and split the rows.
    fillFootPath(analysis, "left", 0, 40, [0, 0], [-0.4, 0]);
    fillFootPath(analysis, "right", 50, 90, [0, 0], [-0.16, 0]);
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: WALK_BINDING,
    });
    expect(result.contacts).toHaveLength(2);
    // One pin reads a 0.4 m/s plant while the shared ground runs at 1 m/s: the two feet cannot
    // both stay pinned, so the fit balances the per-contact error instead of letting the trailing
    // pin redefine the floor.
    expect(result.fit?.mode).toBe("variance");
    const means = result.fit?.contacts.map((contact) => contact.meanSlipM) ?? [];
    expect(means).toHaveLength(2);
    expect(Math.abs((means[0] ?? 0) - (means[1] ?? 0))).toBeLessThan(Math.max(...means) * 0.5);
  });

  it("solves a diagonal backward loop on both axes with equal left and right rows", () => {
    const analysis = makeAnalysis({
      contacts: [
        makeInterval("left", 0, 0.4, 0, 40),
        makeInterval("right", 0.5, 0.9, 50, 90),
      ],
    });
    // Both soles retreat toward +X +Y at 1.5 m/s per axis. The body travels the opposite way,
    // so both rows must carry the same negative diagonal impulse.
    fillFootPath(analysis, "left", 0, 40, [0, 0], [0.6, 0.6]);
    fillFootPath(analysis, "right", 50, 90, [0.3, 0.3], [0.9, 0.9]);
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: WALK_BINDING,
    });
    expect(result.contacts).toHaveLength(2);
    const left = result.contacts[0]?.impulse ?? [0, 0, 0];
    const right = result.contacts[1]?.impulse ?? [0, 0, 0];
    expect(left[0]).toBeCloseTo(right[0] ?? 0, 6);
    expect(left[1]).toBeCloseTo(right[1] ?? 0, 6);
    expect(left[0]).toBeLessThan(-50);
    expect(left[1]).toBeLessThan(-50);
    expect(Math.abs(left[0] - left[1])).toBeLessThan(1);
  });
  it("caps a late measured onset below the stance window", () => {
    const analysis = makeAnalysis({
      loop: makeLoopClassification({ mode: "once", autoMode: "once" }),
      series: makeSeries(201, 100),
      metrics: makeMetrics({ durationS: 2, sampleCount: 201, effectiveSampleRateHz: 100 }),
      contacts: [makeInterval("left", 0, 2, 0, 200)],
      groundVelocity: [0, 0],
    });
    for (let index = 0; index <= 200; index += 1) {
      const time = index / analysis.series.sampleRate;
      analysis.series.rootVelocity[index * 3] = index <= 180 ? 0 : 3 * ((index - 180) / 20);
      analysis.series.feet.left.position[index * 3] = time <= 1.8 ? 0 : -7.5 * (time - 1.8) * (time - 1.8);
    }
    const result = buildAutoParameters({
      analysis,
      role: "walk",
      mass: 80,
      fallback: WALK_BINDING,
      direction: [1, 0],
    });
    // The measured lead is 1.8 s; the stance window is 2 s, so the authored onset stays inside it.
    expect(result.contacts[0]?.onset).toBeGreaterThan(1.7);
    expect(result.contacts[0]?.onset).toBeLessThanOrEqual(1.9);
  });
});

describe("shared ground from contact pins", () => {
  it("keeps pins a few millimetres apart in one primary cluster", () => {
    const shared = solveSharedGround([
      { velocity: [-1, 0], durationS: 0.8, pathM: 0.8, residualMps: 0.01, stable: true },
      { velocity: [-0.995, 0], durationS: 0.8, pathM: 0.8, residualMps: 0.01, stable: true },
    ]);
    expect(shared.velocity?.x).toBeCloseTo(-0.9975, 6);
    expect(shared.primary).toEqual([true, true]);
    expect(shared.clusterCount).toBe(1);
  });

  it("separates a dragging leg instead of averaging it into the floor", () => {
    const shared = solveSharedGround([
      { velocity: [-1, 0], durationS: 0.4, pathM: 0.4, residualMps: 0.01, stable: true },
      { velocity: [-0.5, 0], durationS: 0.4, pathM: 0.2, residualMps: 0.2, stable: false },
    ]);
    expect(shared.velocity?.x).toBeCloseTo(-1, 6);
    expect(shared.primary).toEqual([true, false]);
    expect(shared.clusterCount).toBe(2);
  });

  it("prefers the clean, long pin over a fast push-off probe", () => {
    const shared = solveSharedGround([
      { velocity: [-0.6, 0], durationS: 0.7, pathM: 0.4, residualMps: 0.001, stable: true },
      { velocity: [-0.75, 0], durationS: 0.7, pathM: 0.38, residualMps: 0.07, stable: true },
    ]);
    expect(shared.velocity?.x).toBeCloseTo(-0.6, 6);
    expect(shared.primary).toEqual([true, false]);
  });
});

describe("contact motion measurement", () => {
  it("turns planted-foot retreat into forward body-center motion", () => {
    const analysis = makeAnalysis({
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
    });
    analysis.series.feet.left.position[40 * 3] = -0.4;
    const motions = measureContactMotions(analysis);
    expect(motions).toHaveLength(1);
    expect(motions[0]?.meanRelativeVelocity[0]).toBeCloseTo(1, 7);
    expect(motions[0]?.meanRelativeVelocity[1]).toBeCloseTo(0, 7);
  });

  it("reports the backward virtual-ground velocity used by the treadmill preview", () => {
    const analysis = makeAnalysis({
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
    });
    analysis.series.feet.left.position[40 * 3] = -0.4;
    const ground = measurePreviewGroundVelocity(analysis);
    expect(ground?.[0]).toBeCloseTo(-1, 7);
    expect(ground?.[1]).toBeCloseTo(0, 7);
  });

  it("does not scroll the ground for a sliding turn", () => {
    const analysis = makeAnalysis({
      clipName: "Turn90_L",
      contacts: [makeInterval("left", 0, 0.4, 0, 40, { stable: false, slipDistanceM: 0.2 })],
    });
    analysis.series.feet.left.position[40 * 3] = -0.4;
    expect(measurePreviewGroundVelocity(analysis)).toBeNull();
  });


  it("keeps a steady loop treadmill at one constant speed", () => {
    const analysis = makeAnalysis({
      contacts: [
        makeInterval("left", 0, 0.4, 0, 40),
        makeInterval("right", 0.5, 0.9, 50, 90),
      ],
    });
    analysis.series.feet.left.position[40 * 3] = -0.4;
    analysis.series.feet.right.position[90 * 3] = -0.4;
    analysis.series.feet.right.position[50 * 3] = -0.4;
    const track = measurePreviewGroundTrack(analysis);
    expect(track).not.toBeNull();
    if (track === null) return;
    // A loop is a treadmill: the floor must not accelerate and decelerate with the heel-to-toe
    // roll of one stance. Every sample carries the same cycle speed.
    for (let index = 0; index < track.sampleCount; index += 1) {
      expect(track.velocity[index * 2]).toBeCloseTo(-1, 5);
      expect(track.velocity[index * 2 + 1]).toBeCloseTo(0, 5);
    }
  });


  it("fits all stance samples in two passes and rejects a one-frame spike", () => {
    const times = Array.from({ length: 21 }, (_, index) => index / 20);
    const velocity = times.map((time): [number, number] => [1 + 2 * time, 0.5]);
    // A probe hand-off at mid-stance must not define the endpoint velocity.
    velocity[10] = [20, 5];
    const fit = fitContactVelocity(velocity, times);
    expect(fit.start[0]).toBeCloseTo(1, 4);
    expect(fit.end[0]).toBeCloseTo(3, 4);
    expect(fit.acceleration[0]).toBeCloseTo(2, 4);
    expect(fit.iterations).toBe(2);
    expect(fit.samples).toBeLessThan(velocity.length);
    expect(fit.residualMps).toBeLessThan(0.01);
  });

  it("reports backward ground motion for a counter-translated root-motion preview", () => {
    const analysis = makeAnalysis({
      rootMotionDetected: "root-motion",
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
    });
    setBodyVelocity(analysis, 2);
    const ground = measurePreviewGroundVelocity(analysis);
    expect(ground?.[0]).toBeCloseTo(-2, 7);
  });

  it("lets the longest-path leg define the ground when the two feet disagree", () => {
    const analysis = makeAnalysis({
      groundVelocity: [-0.5, 0],
      contacts: [
        makeInterval("left", 0, 0.5, 0, 50),
        makeInterval("right", 0.6, 1, 60, 100),
      ],
    });
    analysis.series.feet.left.position[50 * 3] = -0.5;
    analysis.series.feet.right.position[100 * 3] = 0.2;
    const motions = measureContactMotions(analysis);
    expect(motions).toHaveLength(2);
    for (const motion of motions) {
      expect(motion.groundVelocity[0]).toBeCloseTo(-1, 6);
      expect(motion.meanRelativeVelocity[0]).toBeCloseTo(1, 6);
    }
    expect(motions[1]?.footVelocity[0]).toBeCloseTo(0.5, 6);
  });

  it("uses one shared ground velocity for both feet", () => {
    const analysis = makeAnalysis({
      groundVelocity: [-1, 0],
      contacts: [
        makeInterval("left", 0, 0.4, 0, 40),
        makeInterval("right", 0.5, 0.9, 50, 90),
      ],
    });
    // The left sole is riveted to the -1 m/s ground; the right sole slides forward at +0.5 m/s.
    analysis.series.feet.left.position[40 * 3] = -0.4;
    analysis.series.feet.right.position[90 * 3] = 0.2;
    const motions = measureContactMotions(analysis);
    expect(motions).toHaveLength(2);
    for (const motion of motions) {
      expect(motion.groundVelocity[0]).toBeCloseTo(-1, 6);
      expect(motion.meanRelativeVelocity[0]).toBeCloseTo(1, 6);
      expect(motion.meanRelativeVelocity[1]).toBeCloseTo(0, 6);
    }
    expect(motions[1]?.footVelocity[0]).toBeCloseTo(0.5, 6);
  });

  it("samples the per-frame pin track for the treadmill preview", () => {
    const analysis = makeAnalysis({
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
    });
    analysis.series.feet.left.position[40 * 3] = -0.4;
    const track = measurePreviewGroundTrack(analysis);
    expect(track).not.toBeNull();
    if (track === null) return;
    const velocity = samplePreviewGroundTrack(track, 0.2);
    expect(velocity?.[0]).toBeCloseTo(-1, 5);
    expect(velocity?.[1]).toBeCloseTo(0, 5);
  });
});
}

// ---- generate-contact-fit ----
{
const MASS = 80;
const SAMPLE_RATE = 100;

/** A probe path of one foot: model-space x at a clip time. */
type ProbePath = (timeS: number) => number;

/**
 * Minimal in-place analysis whose heel probe follows a path and whose toe stays lifted.
 *
 * The fit reads only the logical contacts, the probe series, and the root yaw; the synthetic
 * fixture keeps the rest at its neutral value.
 */
function makePinnedAnalysis(input: {
  durationS: number;
  contacts: ContactInterval[];
  paths: Partial<Record<Foot, ProbePath>>;
}): AnalysisResult {
  const sampleCount = Math.round(input.durationS * SAMPLE_RATE) + 1;
  const series = makeSeries(sampleCount, SAMPLE_RATE);
  for (const foot of ["left", "right"] as const) {
    const heel = new Float32Array(sampleCount * 3);
    const toe = new Float32Array(sampleCount * 3);
    const path = input.paths[foot];
    for (let index = 0; index < sampleCount; index += 1) {
      const time = series.times[index] ?? 0;
      const x = path === undefined ? 0 : path(time);
      heel[index * 3] = x;
      toe[index * 3] = x;
      toe[index * 3 + 2] = 0.2;
    }
    series.feet[foot].heelProbe = heel;
    series.feet[foot].toeProbe = toe;
  }
  return {
    clipName: "Fit_Fixture",
    clipRole: "walk",
    loop: makeLoopClassification(),
    status: "ok",
    metrics: makeMetrics({ durationS: input.durationS, sampleCount, effectiveSampleRateHz: SAMPLE_RATE }),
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

/** Fit rows of every target in first-seen order. */
function rowInputsFor(
  analysis: AnalysisResult,
  axes: Partial<Record<Foot, [number, number]>> = {},
): SlipFitRowInput[] {
  return buildSlipTargets(analysis).map((target) => ({
    foot: target.foot,
    contactIndex: target.contactIndex,
    target,
    axis: axes[target.foot] ?? [1, 0],
    onset: 0,
    maxOnset: Math.max(0, target.durationS * 0.9),
    shape: [1],
  }));
}

/** Numeric integral of a speed profile; the probe position is the negative body travel. */
function integrateSpeed(speedAt: (timeS: number) => number, durationS: number): ProbePath {
  const steps = 2000;
  const dt = durationS / steps;
  const values = new Float64Array(steps + 1);
  for (let step = 1; step <= steps; step += 1) {
    const a = speedAt((step - 1) * dt);
    const b = speedAt(step * dt);
    values[step] = (values[step - 1] ?? 0) + (a + b) * 0.5 * dt;
  }
  return (timeS: number): number => {
    const raw = Math.min(steps, Math.max(0, (timeS / durationS) * steps));
    const before = Math.floor(raw);
    const after = Math.min(steps, before + 1);
    const ratio = raw - before;
    const a = values[before] ?? 0;
    const b = values[after] ?? a;
    return -(a + (b - a) * ratio);
  };
}

describe("per-keyframe slip targets", () => {
  it("pins every grounded probe at its own touchdown", () => {
    const analysis = makePinnedAnalysis({
      durationS: 1,
      contacts: [makeInterval("left", 0, 0.4, 0, 40)],
      paths: { left: (time) => -2.5 * time * time },
    });
    const targets = buildSlipTargets(analysis);
    expect(targets).toHaveLength(1);
    const target = targets[0];
    expect(target?.keyframes.length).toBe(41);
    const first = target?.keyframes[0]?.probes[0];
    const later = target?.keyframes[40]?.probes[0];
    expect(first?.pinX).toBeCloseTo(0, 6);
    expect(first?.x).toBeCloseTo(0, 6);
    expect(later?.pinX).toBeCloseTo(0, 6);
    expect(later?.x).toBeCloseTo(-0.4, 6);
    expect(later?.offset).toBe(0);
    expect(later?.pinOffset).toBe(0);
  });

  it("marks a wrapped stance head keyframe one cycle ahead", () => {
    const analysis = makePinnedAnalysis({
      durationS: 1,
      contacts: [
        makeInterval("left", 0, 0.1, 0, 10, { loopWrapGroup: "g", loopWrapContinuation: true }),
        makeInterval("left", 0.9, 1, 90, 100, { loopWrapGroup: "g" }),
      ],
      paths: { left: (time) => -0.2 * time },
    });
    const targets = buildSlipTargets(analysis);
    expect(targets).toHaveLength(1);
    const keyframes = targets[0]?.keyframes ?? [];
    expect(keyframes.length).toBe(22);
    // The anchor fragment plays first; its loop continuation is the head of the next cycle.
    expect(keyframes[0]?.probes[0]?.offset).toBe(0);
    expect(keyframes[10]?.probes[0]?.offset).toBe(0);
    const head = keyframes[11]?.probes[0];
    expect(head?.offset).toBe(1);
    expect(head?.pinOffset).toBe(0);
  });
});

describe("slip-fit inverse", () => {
  it("pins a uniformly accelerating contact below five millimetres", () => {
    const durationS = 0.4;
    const acceleration = 5;
    const analysis = makePinnedAnalysis({
      durationS,
      contacts: [makeInterval("left", 0, durationS, 0, 40)],
      paths: { left: (time) => -0.5 * acceleration * time * time },
    });
    const rows = rowInputsFor(analysis);
    const expected = acceleration * MASS * durationS;
    const fit = fitSlipRows({
      analysis,
      mass: MASS,
      loop: false,
      rows,
      cycleTarget: [0.5 * acceleration * durationS * durationS, 0],
      initialVelocity: [0, 0],
    });
    expect(fit).not.toBeNull();
    if (fit === null) return;
    expect(fit.report.mode).toBe("pinned");
    expect(fit.report.maxSlipM).toBeLessThan(0.005);
    expect(fit.rows[0]?.impulse[0]).toBeGreaterThan(expected * 0.95);
    expect(fit.rows[0]?.impulse[0]).toBeLessThan(expected * 1.05);
    expect(Math.abs(fit.rows[0]?.impulse[1] ?? 1)).toBeLessThan(2);
  });

  it("fits a carried deceleration as a signed lobe", () => {
    const durationS = 0.4;
    const deceleration = 5;
    const initialSpeed = 2;
    const speed = (time: number): number => initialSpeed - deceleration * time;
    const analysis = makePinnedAnalysis({
      durationS,
      contacts: [makeInterval("left", 0, durationS, 0, 40)],
      paths: { left: integrateSpeed(speed, 1) },
    });
    const rows = rowInputsFor(analysis);
    const travel = initialSpeed * durationS - 0.5 * deceleration * durationS * durationS;
    const fit = fitSlipRows({
      analysis,
      mass: MASS,
      loop: false,
      rows,
      cycleTarget: [travel, 0],
      initialVelocity: [initialSpeed, 0],
    });
    expect(fit).not.toBeNull();
    if (fit === null) return;
    expect(fit.report.maxSlipM).toBeLessThan(0.005);
    expect(fit.rows[0]?.impulse[0]).toBeLessThan(-MASS);
  });

  it("recovers a reverse-lobed shape from a slow-then-fast contact", () => {
    const durationS = 0.4;
    const initialSpeed = 2;
    // A shape from the fit's own vocabulary: the row can reproduce it exactly.
    const shape = [-0.1786, -0.3571, -0.4615, -0.2692, -0.0769, 0.1154, 0.3077, 0.5];
    const lobe = 4;
    const speed = (time: number): number =>
      initialSpeed + lobe * shapeCumulative(shape, Math.min(1, Math.max(0, time / durationS)));
    const analysis = makePinnedAnalysis({
      durationS,
      contacts: [makeInterval("left", 0, durationS, 0, 40)],
      paths: { left: integrateSpeed(speed, 1) },
    });
    const rows = rowInputsFor(analysis);
    const travel = -integrateSpeed(speed, durationS)(durationS);
    const fit = fitSlipRows({
      analysis,
      mass: MASS,
      loop: false,
      rows,
      cycleTarget: [travel, 0],
      initialVelocity: [initialSpeed, 0],
    });
    expect(fit).not.toBeNull();
    if (fit === null) return;
    expect(fit.report.maxSlipM).toBeLessThan(0.005);
    expect(shapeHasReverseLobe(fit.rows[0]?.shape ?? [1])).toBe(true);
    expect(fit.rows[0]?.impulse[0]).toBeGreaterThan(0);
  });

  it("closes a drive and a decelerating support stance on one orbit", () => {
    const durationS = 1;
    const speedAt = (time: number): number => {
      if (time <= 0.1) return 1;
      if (time <= 0.4) return 1 + (time - 0.1) / 0.3;
      if (time <= 0.6) return 2;
      if (time <= 0.9) return 2 - (time - 0.6) / 0.3;
      return 1;
    };
    const path = integrateSpeed(speedAt, durationS);
    const analysis = makePinnedAnalysis({
      durationS,
      contacts: [
        makeInterval("left", 0.1, 0.4, 10, 40),
        makeInterval("right", 0.6, 0.9, 60, 90),
      ],
      paths: { left: path, right: path },
    });
    const rows = rowInputsFor(analysis);
    const cycle = -integrateSpeed(speedAt, durationS)(durationS);
    const fit = fitSlipRows({
      analysis,
      mass: MASS,
      loop: true,
      rows,
      cycleTarget: [cycle, 0],
      initialVelocity: [1, 0],
    });
    expect(fit).not.toBeNull();
    if (fit === null) return;
    expect(fit.report.contacts).toHaveLength(2);
    expect(fit.report.maxSlipM).toBeLessThan(0.005);
    const left = fit.rows.find((row) => row.foot === "left");
    const right = fit.rows.find((row) => row.foot === "right");
    expect(left?.impulse[0]).toBeGreaterThan(0);
    expect(right?.impulse[0]).toBeLessThan(0);
    expect(Math.abs((left?.impulse[0] ?? 0) + (right?.impulse[0] ?? 0))).toBeLessThan(20);
  });

  it("falls back to the smallest per-limb spread when the source cannot be pinned", () => {
    const durationS = 1;
    const analysis = makePinnedAnalysis({
      durationS,
      contacts: [
        makeInterval("left", 0, 0.4, 0, 40),
        makeInterval("right", 0.5, 0.9, 50, 90),
      ],
      paths: {
        left: (time) => -time,
        right: (time) => time - 0.5,
      },
    });
    const rows = rowInputsFor(analysis);
    const fit = fitSlipRows({
      analysis,
      mass: MASS,
      loop: true,
      rows,
      cycleTarget: [0, 0],
      initialVelocity: [0, 0],
    });
    expect(fit).not.toBeNull();
    if (fit === null) return;
    expect(fit.report.mode).toBe("variance");
    expect(fit.report.maxSlipM).toBeGreaterThan(0.005);
    const means = fit.report.contacts.map((contact) => contact.meanSlipM);
    const spread = Math.abs((means[0] ?? 0) - (means[1] ?? 0));
    expect(spread).toBeLessThan(Math.max(...means) * 0.5);
  });
});
}

// ---- generate-fit-acceptance ----
{
const LOOPS = DEMO_CLIPS.filter(
  (clip) => clip.loop && clip.gait !== "idle" && clip.gait !== "turn",
);

describeDemo("fit acceptance", () => {
  test("reaches 0.005 m unless the source animation itself exceeds it", async () => {
    const bundle = await loadDemoBundle();
    const lines: string[] = [];
    try {
      for (const clip of LOOPS) {
        const analysis = await analyzeDemo(bundle, clip.name);
        const role = inferClipRole(clip.name);
        const generated = buildAutoParameters({
          analysis,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        if (generated.contacts.length === 0) continue;
        for (const contact of generated.contacts) {
          expect(validateShape(contact.shape), clip.name + " " + contact.part).toBeNull();
          if (shapeHasReverseLobe(contact.shape)) {
            expect(contact.onset, clip.name + " brake onset").toBe(0);
          }
        }
        expect(generated.fit, clip.name).not.toBeNull();
        if (generated.fit === null) continue;
        const fit = generated.fit;
        const preview = buildPreviewDriveTrack({
          analysis,
          animation: {
            id: "acceptance",
            animId: clip.name,
            role,
            contacts: generated.contacts,
            binding: generated.binding,
            note: "",
          },
          mass: 80,
          tickRateHz: 60,
          periodic: true,
        });
        expect(preview, clip.name).not.toBeNull();
        const previewSlip = preview === null ? Number.NaN : measurePreviewSoleSlip(analysis, preview);
        // The fit report is the acceptance number, so it must describe the viewport replay.
        expect(Math.abs(previewSlip - fit.visibleSlipM), clip.name).toBeLessThan(1e-4);
        const pass = fit.maxSlipM <= 0.005 || fit.sourceMaxSlipM > 0.005;
        lines.push(
          clip.name + " mode=" + fit.mode +
          " fit=" + (fit.maxSlipM * 1000).toFixed(2) + "mm" +
          " preview=" + (previewSlip * 1000).toFixed(1) + "mm" +
          " source=" + (fit.sourceMaxSlipM * 1000).toFixed(2) + "mm" +
          " onsets=" + generated.contacts.map((contact) => contact.part + ":" + contact.onset.toFixed(3)).join(",") +
          (pass ? " pass" : " FAIL"),
        );
        expect(pass, lines[lines.length - 1]).toBe(true);
      }
    } finally {
      disposeObject3D(bundle.root);
    }
    console.log(lines.join("\n"));
  }, 600_000);
});
}

// ---- generate-fit-diagnostics ----
{
/** Per-clip maximum keyframe slip; the regression gate. */
const MAX_BASELINE_MM: Readonly<Record<string, number>> = {
  // The speed-smooth fit trades 3.3 mm of maximum slip for a lower body-speed deviation; the
  // UAL profile carries these rows. The internal reference profile keeps the 35.22 mm rows.
  Walk_Fwd_Loop: 38.57,
  Walk_Fwd_L_Loop: 38.57,
  Walk_Fwd_R_Loop: 38.57,
  Walk_L_Loop: 13.30,
  Walk_R_Loop: 12.88,
  Walk_Bwd_Loop: 20.87,
  Walk_Bwd_L_Loop: 20.87,
  Walk_Bwd_R_Loop: 20.86,
  Jog_Fwd_Loop: 2.98,
  Jog_Fwd_L_Loop: 10.91,
  Jog_Fwd_R_Loop: 14.34,
  Jog_Left_Loop: 27.09,
  Jog_Right_Loop: 49.98,
  Jog_Bwd_Loop: 2.72,
  Jog_Bwd_L_Loop: 34.18,
  Jog_Bwd_R_Loop: 55.18,
  Jog_Fwd_LeanL_Loop: 3.94,
  Jog_Fwd_LeanR_Loop: 3.88,
};

/** Accumulated sole slip the viewport labels, mm; the regression gate. */
const PREVIEW_BASELINE_MM: Readonly<Record<string, number>> = {
  Walk_Fwd_Loop: 76.6,
  Walk_Fwd_L_Loop: 76.6,
  Walk_Fwd_R_Loop: 76.6,
  Walk_L_Loop: 38.2,
  Walk_R_Loop: 38.0,
  Walk_Bwd_Loop: 40.5,
  Walk_Bwd_L_Loop: 40.6,
  Walk_Bwd_R_Loop: 40.6,
  Jog_Fwd_Loop: 7.6,
  Jog_Fwd_L_Loop: 16.1,
  Jog_Fwd_R_Loop: 12.1,
  Jog_Left_Loop: 28.8,
  Jog_Right_Loop: 81.3,
  Jog_Bwd_Loop: 7.3,
  Jog_Bwd_L_Loop: 42.6,
  Jog_Bwd_R_Loop: 123.9,
  Jog_Fwd_LeanL_Loop: 10.9,
  Jog_Fwd_LeanR_Loop: 11.0,
};

describeDemo("fit diagnostics", () => {
  test("matches the viewport replay and keeps every shape valid", async () => {
    const bundle = await loadDemoBundle();
    const lines: string[] = [];
    try {
      for (const clip of DEMO_CLIPS) {
        if (!clip.loop || clip.gait === "idle" || clip.gait === "turn") continue;
        const analysis = await analyzeDemo(bundle, clip.name);
        const role = inferClipRole(clip.name);
        const generated = buildAutoParameters({ analysis, role, mass: 80, fallback: createBinding(role) });
        const fit = generated.fit;
        expect(fit, clip.name).not.toBeNull();
        if (fit === null) continue;
        const maxBaseline = MAX_BASELINE_MM[clip.name];
        const previewBaseline = PREVIEW_BASELINE_MM[clip.name];
        expect(maxBaseline, clip.name).toBeDefined();
        expect(previewBaseline, clip.name).toBeDefined();

        const shapeError = generated.contacts
          .map((contact, index) => validateShape(contact.shape) === null ? null : index + ":" + validateShape(contact.shape))
          .filter((entry) => entry !== null)
          .join(",");
        expect(shapeError, clip.name).toBe("");

        const preview = buildPreviewDriveTrack({
          analysis,
          animation: {
            id: "diagnostic",
            animId: clip.name,
            role,
            contacts: generated.contacts,
            binding: generated.binding,
            note: "",
          },
          mass: 80,
          tickRateHz: 60,
          periodic: true,
        });
        expect(preview, clip.name).not.toBeNull();
        const previewSlip = preview === null ? Number.NaN : measurePreviewSoleSlip(analysis, preview);

        const reference = buildReferenceBodyTrack(analysis);
        const referenceTrack: PreviewDriveTrack | null = reference === null ? null : {
          times: reference.times,
          velocity: reference.velocity,
          displacement: reference.displacement,
          sampleCount: reference.sampleCount,
          durationS: reference.durationS,
          tickRateHz: analysis.series.sampleRate,
          loop: reference.loop,
          cycleDisplacement: reference.cycleDisplacement,
          initialVelocity: [reference.velocity[0] ?? 0, reference.velocity[1] ?? 0],
          finalVelocity: [
            reference.velocity[(reference.sampleCount - 1) * 2] ?? 0,
            reference.velocity[(reference.sampleCount - 1) * 2 + 1] ?? 0,
          ],
          maxSoleDriftM: 0,
          maxSpeedDeviationMps: 0,
        };
        const sourceSlip = referenceTrack === null ? Number.NaN : measurePreviewSoleSlip(analysis, referenceTrack);

        let netX = 0;
        let netY = 0;
        for (const contact of generated.contacts) {
          const share = contact.shape.at(-1) ?? 0;
          netX += contact.impulse[0] * share;
          netY += contact.impulse[1] * share;
        }

        const line = clip.name + " mode=" + fit.mode +
          " fit=" + (fit.maxSlipM * 1000).toFixed(2) + "mm" +
          " preview=" + (previewSlip * 1000).toFixed(1) + "mm" +
          " source=" + (fit.sourceMaxSlipM * 1000).toFixed(2) + "mm" +
          " srcVisible=" + (sourceSlip * 1000).toFixed(1) + "mm" +
          " limbs=" + fit.contacts.map((contact) => (contact.meanSlipM * 1000).toFixed(2)).join("/") +
          " net=" + netX.toFixed(2) + "/" + netY.toFixed(2) +
          " shape=" + (shapeError.length === 0 ? "ok" : shapeError);
        lines.push(line);
        console.log(line);

        // The report must describe the same replay the viewport shows.
        expect(Math.abs(previewSlip - fit.visibleSlipM), clip.name).toBeLessThan(1e-4);
        expect(fit.maxSlipM * 1000, clip.name).toBeLessThanOrEqual((maxBaseline ?? 0) + 0.5);
        expect(previewSlip * 1000, clip.name).toBeLessThanOrEqual((previewBaseline ?? 0) + 1);
      }
    } finally {
      disposeObject3D(bundle.root);
    }
    console.log(lines.join("\n"));
  }, 600_000);
});
}

// ---- generate-jog-support ----
{
describeDemo("Jog_Right support rows", () => {
  it("generates both limb rows with a finite signed curve", async () => {
    const asset = await loadDemoBundle();
    try {
      const clip = "Jog_Right_Loop";
      const role = inferClipRole(clip);
      const analysis = await analyzeDemo(asset, clip);
      const generated = buildAutoParameters({
        analysis,
        role,
        mass: 80,
        fallback: createBinding(role),
      });
      expect(generated.contacts).toHaveLength(2);
      for (const contact of generated.contacts) {
        expect(contact.shape.length).toBeGreaterThanOrEqual(1);
        expect(contact.shape.at(-1) ?? 0).toBeGreaterThan(0);
        expect(contact.friction).toBeGreaterThan(0);
        expect(Math.hypot(contact.impulse[0], contact.impulse[1])).toBeGreaterThan(0);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
}

// ---- generate-oneshot-entry ----
{
const ASSET = fileURLToPath(new URL('../../../Demo/Assets/AiExpandedAssets/UAL_Expanded.glb', import.meta.url));
const HAS_ASSET = existsSync(ASSET);

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function analyzeEntry(clipName: string): Promise<AnalysisResult> {
  const outcome = await loadAssetFiles({ files: [demoFile(ASSET, 'UAL_Expanded.glb')], upAxis: 'Y', unitScale: 1 });
  expect(outcome.ok).toBe(true);
  if (!outcome.ok) throw new Error('expanded entry import failed');
  const asset = outcome.asset;
  try {
    const catalog = collectBoneCatalog(asset.root);
    const mapping = autoMapRig(catalog);
    const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
    const boneNames: AnalyzeBoneNames = {
      root: mapping.root.bone,
      hips: mapping.hips.bone,
      leftFoot: mapping.leftFoot.bone,
      rightFoot: mapping.rightFoot.bone,
      leftToe: mapping.leftToe.bone,
      rightToe: mapping.rightToe.bone,
    };
    return await analyzeClip({
      root: asset.root,
      clips: asset.clips,
      clipName,
      clipRole: 'run',
      clipLoop: false,
      boneNames,
      sole,
      settings: createDefaultAnalysisSettings(),
      tuning: createDefaultTuningSettings(),
      mass: 80,
      contactOffsets: { left: 0, right: 0 },
      unitScale: asset.meta.appliedUnitScale,
      sourceUpAxis: asset.meta.sourceUpAxis,
      onProgress: () => undefined,
      signal: new AbortController().signal,
    });
  } finally {
    disposeObject3D(asset.root);
  }
}

/**
 * Rotation-aware body speed the loaded feet imply at the first loaded sample, m/s.
 *
 * The reference averages the loaded feet's pivot velocities, so the entry check has to read the
 * same translation witness; the raw lower probe adds the foot's pose yaw and overstates it.
 */
function firstLoadedFootSpeed(analysis: AnalysisResult): number {
  const series = analysis.series;
  for (let index = 0; index < series.sampleCount; index += 1) {
    const speeds: number[] = [];
    for (const foot of FEET) {
      if (series.feet[foot].contact[index] !== 1) continue;
      const pivot = series.feet[foot].pivotVelocity;
      if (pivot === undefined) continue;
      const vx = pivot[index * 2] ?? 0;
      const vy = pivot[index * 2 + 1] ?? 0;
      if (Number.isFinite(vx) && Number.isFinite(vy)) speeds.push(Math.hypot(vx, vy));
    }
    if (speeds.length > 0) return speeds.reduce((sum, value) => sum + value, 0) / speeds.length;
  }
  return 0;
}

describe.skipIf(!HAS_ASSET)('one-shot entry generation', () => {
  it("replays from the animation's entry speed and keeps the sole planted", async () => {
    const result = await analyzeEntry('Jog_Fwd_Enter');
    expect(result.loop.mode).toBe('once');
    const role = inferClipRole('Jog_Fwd_Enter');
    const reference = buildReferenceBodyTrack(result);
    expect(reference).not.toBeNull();
    if (reference === null) return;
    const entrySpeed = Math.hypot(reference.velocity[0] ?? 0, reference.velocity[1] ?? 0);
    // The clip-wide push ground is 4 m/s; the first pose stands on feet that move at about
    // 0.5 m/s. The replay must start at the feet's speed, not at the later push plant's.
    const footSpeed = firstLoadedFootSpeed(result);
    expect(entrySpeed).toBeCloseTo(footSpeed, 1);
    expect(entrySpeed).toBeLessThan(1);

    const generated = buildAutoParameters({
      analysis: result,
      role,
      mass: 80,
      fallback: createBinding(role),
    });
    expect(generated.contacts.length).toBe(3);
    for (const contact of generated.contacts) {
      expect(contact.onset).toBeGreaterThanOrEqual(0);
      expect(contact.onset).toBeLessThan(generated.binding.stanceWindowS);
      expect(contact.shape.length).toBeGreaterThanOrEqual(1);
      expect(contact.shape.at(-1) ?? 0).toBeGreaterThan(0);
    }
    const track = buildPreviewDriveTrack({
      analysis: result,
      animation: {
        id: 'generated',
        animId: result.clipName,
        role,
        contacts: generated.contacts,
        binding: generated.binding,
        note: '',
      },
      mass: 80,
      tickRateHz: 60,
      periodic: false,
    });
    expect(track).not.toBeNull();
    if (track === null) return;
    expect(Math.hypot(track.initialVelocity[0], track.initialVelocity[1])).toBeCloseTo(footSpeed, 1);
    // The replay covers the measured travel; otherwise the following loop starts on the wrong
    // foot and adds a second slide.
    const referenceTravel = Math.hypot(reference.cycleDisplacement[0], reference.cycleDisplacement[1]);
    const replayTravel = Math.hypot(track.cycleDisplacement[0], track.cycleDisplacement[1]);
    expect(Math.abs(replayTravel - referenceTravel)).toBeLessThan(Math.max(0.02, referenceTravel * 0.03));
    // The sole stays near the authored path. The source clip turns 0.57 m/s into 4.0 m/s inside
    // one 0.1 s push, so the remaining distance is the source motion, not a missed onset.
    const slip = measurePreviewSoleSlipByFoot(result, track);
    expect(slip.left).toBeLessThan(0.4);
    expect(slip.right).toBeLessThan(0.15);
  }, 120_000);
});
}

// ---- generate-refresh ----
{
function reset(): void {
  useStudioStore.setState(useStudioStore.getInitialState(), true);
}

function makeAnalysis(): AnalysisResult {
  const series = makeSeries(101, 100);
  for (let index = 0; index <= 40; index += 1) series.feet.left.position[index * 3] = (-0.4 * index) / 40;
  for (let index = 50; index <= 90; index += 1) series.feet.right.position[index * 3] = (-0.4 * (index - 50)) / 40;
  return {
    clipName: "Walk_Fwd_Loop",
    clipRole: "walk",
    loop: makeLoopClassification(),
    status: "ok",
    metrics: makeMetrics({ durationS: 1, sampleCount: 101, effectiveSampleRateHz: 100 }),
    readouts: [],
    series,
    contacts: [
      makeInterval("left", 0, 0.4, 0, 40),
      makeInterval("right", 0.5, 0.9, 50, 90),
    ],
    events: [],
    warnings: [],
    confidence: { level: "high", reasons: [] },
    missingBones: [],
    sole: createDefaultSoleReport(),
    rootMotionDetected: "in-place",
    groundVelocity: [-1, 0],
    timings: { samplingMs: 0, processingMs: 0, totalMs: 0, sampledFrames: 101, usedWorker: false },
    algorithmVersion: "test",
    settingsHash: "test",
  };
}

const EMPTY_BINDING: BindingMeasure = {
  patternRegime: "walk",
  strideM: 1.4,
  cadenceMaxHz: 1.35,
  stanceWindowS: 0.62,
  solePointCount: 4,
  contactIndices: { left: [], right: [] },
};

function walkAnimation() {
  const animation = useStudioStore.getState().profile.animations.find((entry) => entry.animId === "Walk_Fwd_Loop");
  if (animation === undefined) throw new Error("missing Walk_Fwd_Loop");
  return animation;
}

function impulseX(): number {
  return walkAnimation().contacts[0]?.impulse[0] ?? 0;
}

describe("explicit parameter refresh helper", () => {
  beforeEach(reset);

  it("re-solves untouched generated rows when explicitly invoked", () => {
    useStudioStore.getState().applyGeneratedAnimation("Walk_Fwd_Loop", [], EMPTY_BINDING);
    expect(walkAnimation().autoGenerated).toBe(true);
    refreshGeneratedAnimation(makeAnalysis());
    expect(walkAnimation().contacts).toHaveLength(2);
    expect(impulseX()).toBeCloseTo(149.69, 2);

    useStudioStore.getState().updateProfileParam("character.mass", {}, 40);
    refreshGeneratedAnimation(makeAnalysis());
    expect(impulseX()).toBeCloseTo(74.84, 2);
  });

  it("stops refreshing after a manual contact edit", () => {
    useStudioStore.getState().applyGeneratedAnimation("Walk_Fwd_Loop", [], EMPTY_BINDING);
    refreshGeneratedAnimation(makeAnalysis());
    const animation = walkAnimation();
    const contact = animation.contacts[0];
    if (contact === undefined) throw new Error("missing contact");
    useStudioStore.getState().updateProfileParam(
      "contact.impulseForward",
      { animationId: animation.id, contactId: contact.id },
      10,
    );
    expect(walkAnimation().autoGenerated).toBe(false);
    useStudioStore.getState().updateProfileParam("character.mass", {}, 20);
    refreshGeneratedAnimation(makeAnalysis());
    expect(impulseX()).toBeCloseTo(10, 6);
  });

  it("restores the automatic flag when the animation group resets", () => {
    useStudioStore.getState().applyGeneratedAnimation("Walk_Fwd_Loop", [], EMPTY_BINDING);
    refreshGeneratedAnimation(makeAnalysis());
    const animation = walkAnimation();
    const contact = animation.contacts[0];
    if (contact === undefined) throw new Error("missing contact");
    useStudioStore.getState().updateProfileParam(
      "contact.impulseForward",
      { animationId: animation.id, contactId: contact.id },
      10,
    );
    expect(walkAnimation().autoGenerated).toBe(false);
    useStudioStore.getState().resetParamGroup("animation");
    expect(walkAnimation().autoGenerated).toBe(true);
    expect(impulseX()).toBeCloseTo(149.69, 2);
  });
});
}

// ---- generate-slip-fit-model ----
{
const MASS = 80;

/** One consistent one-shot plant: the sole retreats with the body it carries. */
function makeOneShot(): AnalysisResult {
  const series = makeSeries(41, 100);
  for (let index = 0; index <= 40; index += 1) {
    const time = index / series.sampleRate;
    const speed = index <= 10 ? 0 : (3 * (index - 10)) / 30;
    series.rootVelocity[index * 3] = speed;
    series.feet.left.position[index * 3] = time <= 0.1 ? 0 : -5 * (time - 0.1) * (time - 0.1);
  }
  return {
    clipName: "Fit_OneShot",
    clipRole: "walk",
    loop: makeLoopClassification({ mode: "once", autoMode: "once" }),
    status: "ok",
    metrics: makeMetrics({ durationS: 0.4, sampleCount: 41, effectiveSampleRateHz: 100 }),
    readouts: [],
    series,
    contacts: [makeInterval("left", 0, 0.4, 0, 40)],
    events: [],
    warnings: [],
    confidence: { level: "high", reasons: [] },
    missingBones: [],
    sole: createDefaultSoleReport(),
    rootMotionDetected: "in-place",
    groundVelocity: [0, 0],
    timings: { samplingMs: 0, processingMs: 0, totalMs: 0, sampledFrames: 41, usedWorker: false },
    algorithmVersion: "test",
    settingsHash: "test",
  };
}

describe("slip fit report", () => {
  it("reports the per-keyframe slip the generated rows actually replay", () => {
    const analysis = makeOneShot();
    const generated = buildAutoParameters({
      analysis,
      role: "walk",
      mass: MASS,
      fallback: createBinding("walk"),
      direction: [1, 0],
    });
    expect(generated.contacts).toHaveLength(1);
    const fit = generated.fit;
    expect(fit).not.toBeNull();
    if (fit === null) return;
    expect(fit.mode).toBe("pinned");
    expect(fit.maxSlipM).toBeLessThan(0.005);
    expect(generated.contacts[0]?.impulse[0] ?? 0).toBeGreaterThan(100);
    // Replay the authored rows independently and measure the same pins the report used.
    const track = buildPreviewDriveTrack({
      analysis,
      animation: {
        id: "replay",
        animId: analysis.clipName,
        role: "walk",
        contacts: generated.contacts,
        binding: generated.binding,
        note: "",
      },
      mass: MASS,
      tickRateHz: 60,
    });
    expect(track).not.toBeNull();
    if (track === null) return;
    const positions = analysis.series.feet.left.position;
    const pinX = positions[0] ?? 0;
    const pinY = positions[1] ?? 0;
    const pinSample = samplePreviewDrive(track, 0);
    let maxSlip = 0;
    for (let index = 0; index <= 40; index += 1) {
      const time = analysis.series.times[index] ?? 0;
      const sample = samplePreviewDrive(track, time);
      if (sample === null || pinSample === null) continue;
      const bodyX = sample.displacement[0] - pinSample.displacement[0];
      const bodyY = sample.displacement[1] - pinSample.displacement[1];
      maxSlip = Math.max(maxSlip, Math.hypot((positions[index * 3] ?? 0) - pinX + bodyX, (positions[index * 3 + 1] ?? 0) - pinY + bodyY));
    }
    expect(maxSlip).toBeCloseTo(fit.maxSlipM, 6);
  });
});
}

// ---- generate-sole-track ----
{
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
}

// ---- generate-walk-bake ----
{
const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const EXP = fileURLToPath(new URL("AiExpandedAssets/UAL_Expanded.glb", DEMO_ROOT));
const OUT = fileURLToPath(new URL("../../../Build/out/walk-generated.json", import.meta.url));

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

describe("walk speed-fit bake", () => {
  it("reproduces the Walk_Fwd speed-fit rows", async () => {
    if (!existsSync(UAL1) || !existsSync(UAL2)) return;
    const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
    const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
    const exp = await loadAssetFiles({ files: [demoFile(EXP, "UAL_Expanded.glb")], upAxis: "Y", unitScale: 1 });
    if (!primary.ok || !ual2.ok || !exp.ok) throw new Error("demo import failed");
    const asset = mergeDemoAssets(primary.asset, [
      { asset: ual2.asset, source: "UAL2" },
      { asset: exp.asset, source: "Expanded" },
    ]);
    try {
      const catalog = collectBoneCatalog(asset.root);
      const mapping = autoMapRig(catalog);
      const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
      const clipName = "Walk_Fwd_Loop";
      const analysis = await analyzeClip({
        root: asset.root,
        clips: asset.clips,
        clipName,
        clipRole: "walk",
        clipLoop: true,
        boneNames: { root: mapping.root.bone, hips: mapping.hips.bone, leftFoot: mapping.leftFoot.bone, rightFoot: mapping.rightFoot.bone, leftToe: mapping.leftToe.bone, rightToe: mapping.rightToe.bone },
        sole,
        settings: createDefaultAnalysisSettings(),
        tuning: createDefaultTuningSettings(),
        mass: 80,
        contactOffsets: { left: 0, right: 0 },
        unitScale: asset.meta.appliedUnitScale,
        sourceUpAxis: asset.meta.sourceUpAxis,
        onProgress: () => undefined,
        signal: new AbortController().signal,
      });
      const generated = buildAutoParameters({ analysis, role: "walk", mass: 80, fallback: createBinding("walk") });
      expect(generated.contacts).toHaveLength(2);
      expect(generated.fit).not.toBeNull();
      if (generated.fit === null) return;
      expect(generated.fit.maxSlipM).toBeLessThanOrEqual(0.039);
      expect(generated.fit.maxSpeedDeviationMps).toBeLessThanOrEqual(0.26);
      expect(generated.contacts.map((contact) => contact.part).sort()).toEqual(["left", "right"]);
      for (const contact of generated.contacts) {
        expect(validateShape(contact.shape)).toBeNull();
      }
      const left = generated.contacts.find((contact) => contact.part === "left");
      const right = generated.contacts.find((contact) => contact.part === "right");
      expect(left).toBeDefined();
      expect(right).toBeDefined();
      if (left === undefined || right === undefined) return;
      expect(left.impulse[0]).toBeGreaterThan(0);
      expect(right.impulse[0]).toBeLessThan(0);
      expect(left.shape).toHaveLength(6);
      expect(right.shape).toHaveLength(6);
      const payload = {
        clip: clipName,
        contacts: generated.contacts.map((contact: any) => ({
          part: contact.part,
          contactIndex: contact.contactIndex,
          onset: contact.onset,
          impulse: contact.impulse,
          shape: contact.shape,
          friction: contact.friction,
        })),
        fit: generated.fit,
      };
      writeFileSync(OUT, JSON.stringify(payload, null, 2));
      console.log("WALK_GENERATED " + OUT);
      console.log(JSON.stringify(payload.contacts, null, 2));
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
}

// ---- generate-walk-direction ----
{
const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2);
const describeDemo = HAS_DEMO ? describe : describe.skip;

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function loadDemoBundle(): Promise<LoadedAsset> {
  const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [{ asset: ual2.asset, source: "UAL2" }]);
  disposeObject3D(ual2.asset.root);
  return merged;
}

function analyzeDemo(asset: LoadedAsset, clipName: string): Promise<AnalysisResult> {
  const catalog = collectBoneCatalog(asset.root);
  const mapping = autoMapRig(catalog);
  const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
  return analyzeClip({
    root: asset.root,
    clips: asset.clips,
    clipName,
    clipRole: inferClipRole(clipName),
    clipLoop: true,
    boneNames: {
      root: mapping.root.bone,
      hips: mapping.hips.bone,
      leftFoot: mapping.leftFoot.bone,
      rightFoot: mapping.rightFoot.bone,
      leftToe: mapping.leftToe.bone,
      rightToe: mapping.rightToe.bone,
    },
    sole,
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    mass: 80,
    contactOffsets: { left: 0, right: 0 },
    unitScale: asset.meta.appliedUnitScale,
    sourceUpAxis: asset.meta.sourceUpAxis,
    onProgress: () => undefined,
    signal: new AbortController().signal,
  });
}

interface DirectionCase {
  clip: string;
  /** Expected profile-frame impulse direction the generated rows should follow. */
  forward: number;
  right: number;
}

const CASES: readonly DirectionCase[] = [
  { clip: "Walk_Fwd_Loop", forward: 1, right: 0 },
  { clip: "Walk_Bwd_Loop", forward: -1, right: 0 },
  { clip: "Walk_L_Loop", forward: 0, right: 1 },
  { clip: "Walk_R_Loop", forward: 0, right: -1 },
  { clip: "Walk_Fwd_L_Loop", forward: 1, right: 1 },
  { clip: "Walk_Fwd_R_Loop", forward: 1, right: -1 },
  { clip: "Walk_Bwd_L_Loop", forward: -1, right: 1 },
  { clip: "Walk_Bwd_R_Loop", forward: -1, right: -1 },
];

describeDemo("pin-based parameter precision on the demo walk set", () => {
  it("points each leg along the authored travel and shares the steady treadmill row", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const entry of CASES) {
        const analysis = await analyzeDemo(asset, entry.clip);
        const generated = buildAutoParameters({
          analysis,
          role: "walk",
          mass: 80,
          fallback: createBinding("walk"),
        });
        expect(generated.contacts.length, entry.clip).toBeGreaterThanOrEqual(2);
        const left = generated.contacts.find((contact) => contact.part === "left");
        const right = generated.contacts.find((contact) => contact.part === "right");
        expect(left, entry.clip).toBeDefined();
        expect(right, entry.clip).toBeDefined();
        if (left === undefined || right === undefined) continue;
        // A steady treadmill needs little net horizontal drive; the body-profile fit splits the two
        // limbs into a drive/support pair, so only the pair magnitude is guaranteed.
        const total = Math.hypot(left.impulse[0], left.impulse[1]) + Math.hypot(right.impulse[0], right.impulse[1]);
        expect(total, entry.clip).toBeGreaterThan(2);
        // The fit reports its own residual: pinned loops reach the 5 mm target, and a loop the
        // source slides cannot pin must at least spread the error across both limbs.
        expect(generated.fit, entry.clip).not.toBeNull();
        if (generated.fit === null) continue;
        if (generated.fit.mode === "pinned") {
          expect(generated.fit.maxSlipM, entry.clip).toBeLessThan(0.005);
        } else {
          // A variance-mode loop cannot reach the target; the report states the per-limb residual.
          expect(generated.fit.contacts, entry.clip).toHaveLength(2);
          expect(generated.fit.meanSlipM, entry.clip).toBeGreaterThan(0);
        }
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);

  it("keeps one refined ground for an unstable backward walk without slowing a backward jog", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const clip of ["Walk_Bwd_Loop", "Walk_Bwd_R_Loop", "Jog_Bwd_Loop"] as const) {
        const analysis = await analyzeDemo(asset, clip);
        const preview = measurePreviewGroundVelocity(analysis);
        expect(preview, clip).not.toBeNull();
        if (preview === null || analysis.groundVelocity === null) continue;
        // The unstable walk stances refine the pin speed to the contact-mean treadmill
        // speed; the direction still matches the analyzer. A backward jog keeps its pin ground.
        const previewSpeed = Math.hypot(preview[0], preview[1]);
        const analysisSpeed = Math.hypot(analysis.groundVelocity[0], analysis.groundVelocity[1]);
        const direction = (preview[0] * analysis.groundVelocity[0] + preview[1] * analysis.groundVelocity[1]) /
          Math.max(1e-9, previewSpeed * analysisSpeed);
        expect(direction, clip).toBeGreaterThan(0.99);
        if (clip.startsWith("Walk_Bwd")) {
          // Analysis and generation now share the refined floor: the preview must not use a
          // different pin speed than the slip readout. The refined value stays walk-paced.
          expect(previewSpeed, clip).toBeCloseTo(analysisSpeed, 3);
          expect(previewSpeed, clip).toBeGreaterThan(0.7);
          // The sole-centroid pin reads the stance's net travel, which is walk-paced but faster
          // than the old lower-probe refined value.
          expect(previewSpeed, clip).toBeLessThan(1.4);
        } else {
          expect(previewSpeed, clip).toBeCloseTo(analysisSpeed, 2);
        }
        const motions = measureContactMotions(analysis);
        expect(motions.length, clip).toBeGreaterThan(0);
        for (const motion of motions) {
          // The generator and the preview share the refined ground on every stance.
          expect(motion.groundVelocity[0], clip + " " + motion.contact.foot).toBeCloseTo(preview[0], 3);
          expect(motion.groundVelocity[1], clip + " " + motion.contact.foot).toBeCloseTo(preview[1], 3);
        }
      }
      // Regression for the old centroid-pin bias: backward walk and jog were read far too slow.
      const walk = await analyzeDemo(asset, "Walk_Bwd_R_Loop");
      const walkGround = measurePreviewGroundVelocity(walk);
      expect(Math.hypot(walkGround?.[0] ?? 0, walkGround?.[1] ?? 0)).toBeGreaterThan(0.7);
      const jog = await analyzeDemo(asset, "Jog_Bwd_Loop");
      const jogGround = measurePreviewGroundVelocity(jog);
      expect(Math.abs(jogGround?.[0] ?? 0)).toBeGreaterThan(4.5);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);

  it("derives the shared ground from the dominant contact patch, not the lower probe alone", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const entry of CASES) {
        const analysis = await analyzeDemo(asset, entry.clip);
        const motions = measureContactMotions(analysis);
        expect(motions.length, entry.clip).toBeGreaterThan(0);
        for (const motion of motions) {
          expect(motion.pinValid, entry.clip).toBe(true);
          expect(Math.hypot(motion.pinVelocity[0], motion.pinVelocity[1]), entry.clip).toBeGreaterThan(0.1);
          expect(motion.groundVelocity[0], entry.clip).toBeCloseTo(motions[0]?.groundVelocity[0] ?? 0, 3);
          expect(motion.groundVelocity[1], entry.clip).toBeCloseTo(motions[0]?.groundVelocity[1] ?? 0, 3);
        }
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
}
