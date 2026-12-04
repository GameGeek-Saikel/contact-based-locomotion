import { describe, expect, it } from "vitest";
import type { AnalysisResult } from "../types/analysis";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { buildPreviewDriveTrack, samplePreviewDrive } from "../core/simulation/drivePreview";
import { createBinding } from "../core/profile/defaults";
import { makeInterval, makeLoopClassification, makeMetrics, makeSeries } from "./analysis-fixtures";
import { createDefaultSoleReport } from "../state/defaults";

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
