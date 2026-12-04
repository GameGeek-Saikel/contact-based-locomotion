import { describe, expect, it } from "vitest";
import {
  clampIndex,
  contactingFeet,
  contactAt,
  indexAtTime,
  interpolateScalar,
  interpolateVec3,
  isFootInContact,
  maxVectorMagnitude,
  readScalar,
  readVec3,
  timeAt,
} from "../core/analysis/series";
import type { AnalysisResult } from "../types/analysis";
import { makeInterval, makeLoopClassification, makeSeries } from "./analysis-fixtures";

describe("series interpolation", () => {
  it("clamps sample indices into the series range", () => {
    const series = makeSeries(11, 10);
    expect(clampIndex(series, -3)).toBe(0);
    expect(clampIndex(series, 99)).toBe(10);
    expect(clampIndex(series, 4.9)).toBe(4);
  });

  it("maps times to the nearest sample and back", () => {
    const series = makeSeries(11, 10);
    expect(indexAtTime(series, 0.35)).toBe(4);
    expect(indexAtTime(series, 0.34)).toBe(3);
    expect(timeAt(series, 4)).toBeCloseTo(0.4, 8);
    expect(indexAtTime(series, 10)).toBe(10);
  });

  it("linearly interpolates packed vectors", () => {
    const series = makeSeries(11, 10);
    for (let index = 0; index < series.sampleCount; index += 1) {
      series.rootPosition[index * 3] = index * 2;
    }
    expect(interpolateVec3(series.rootPosition, series, 0.05)[0]).toBeCloseTo(1, 6);
    expect(interpolateVec3(series.rootPosition, series, 0.1)[0]).toBeCloseTo(2, 6);
    expect(interpolateVec3(series.rootPosition, series, 1.0)[0]).toBeCloseTo(20, 6);
  });

  it("linearly interpolates scalars", () => {
    const series = makeSeries(11, 10);
    for (let index = 0; index < series.sampleCount; index += 1) series.rootYaw[index] = index * 0.5;
    expect(interpolateScalar(series.rootYaw, series, 0.25)).toBeCloseTo(1.25, 6);
  });

  it("reads packed array values safely", () => {
    const array = new Float32Array([1, 2, 3, 4, 5, 6]);
    expect(readVec3(array, 1)).toEqual([4, 5, 6]);
    expect(readScalar(array, 5)).toBe(6);
    expect(readScalar(array, 99)).toBe(0);
  });

  it("measures the largest vector magnitude", () => {
    expect(maxVectorMagnitude(new Float32Array([3, 4, 0, 1, 0, 0]))).toBe(5);
  });
});

describe("contact lookups", () => {
  it("reports contact flags and intervals at a time", () => {
    const series = makeSeries(11, 10);
    series.feet.left.contact[2] = 1;
    series.feet.left.contact[3] = 1;
    const interval = makeInterval("left", 0.2, 0.3, 2, 3);
    const result: AnalysisResult = {
      clipName: "test",
      clipRole: "walk",
      loop: makeLoopClassification(),
      status: "ok",
      metrics: { durationS: 1, sampleCount: 11, effectiveSampleRateHz: 10 } as AnalysisResult["metrics"],
      readouts: [],
      series,
      contacts: [interval],
      events: [],
      warnings: [],
      confidence: { level: "medium", reasons: [] },
      missingBones: [],
      sole: {} as AnalysisResult["sole"],
      rootMotionDetected: "root-motion",
      groundVelocity: [0, 0],
      timings: { samplingMs: 0, processingMs: 0, totalMs: 0, sampledFrames: 11, usedWorker: false },
      algorithmVersion: "test",
      settingsHash: "test",
    };
    expect(isFootInContact(result, "left", 0.2)).toBe(true);
    expect(isFootInContact(result, "right", 0.2)).toBe(false);
    expect(contactingFeet(result, 0.25)).toEqual(["left"]);
    expect(contactAt(result, "left", 0.25)?.startIndex).toBe(2);
    expect(contactAt(result, "left", 0.9)).toBeNull();
  });
});
