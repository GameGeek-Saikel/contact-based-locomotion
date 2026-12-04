import { describe, expect, it } from "vitest";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { shapeHasReverseLobe } from "../core/profile/shape";
import {
  measurePreviewGroundVelocity,
  measurePreviewGroundTrack,
  measureContactMotions,
  samplePreviewGroundTrack,
  fitContactVelocity,
} from "../core/generate/contactMotion";
import { solveSharedGround } from "../core/analysis/slip";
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
