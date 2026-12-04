import { describe, expect, it } from "vitest";
import type { AnalysisResult, ContactInterval } from "../types/analysis";
import type { Foot } from "../types/common";
import { buildSlipTargets } from "../core/generate/contactFit";
import { fitSlipRows, type SlipFitRowInput } from "../core/generate/slipFit";
import { shapeCumulative, shapeHasReverseLobe } from "../core/profile/shape";
import { makeInterval, makeLoopClassification, makeMetrics, makeSeries } from "./analysis-fixtures";
import { createDefaultSoleReport } from "../state/defaults";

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
