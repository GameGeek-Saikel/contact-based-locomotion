import { describe, expect, it } from "vitest";
import { buildWarnings, type WarningInput } from "../core/analysis/warnings";
import type { AnalysisWarningCode } from "../types/analysis";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import { makeInterval, makeMetrics } from "./analysis-fixtures";

const SPEC_CODES: readonly AnalysisWarningCode[] = [
  "missing-bones",
  "no-stable-contact",
  "foot-penetration",
  "contact-slip",
  "com-outside-support",
  "acceleration-spike",
  "friction-high",
  "clip-too-short",
  "in-place-clip",
  "root-motion-mismatch",
  "sample-spike",
  "unit-scale-suspect",
  "degenerate-skeleton",
];

function warningInput(overrides: Partial<WarningInput> = {}): WarningInput {
  return {
    durationS: 2,
    sampleCount: 201,
    effectiveSampleRateHz: 100,
    requestedSampleRateHz: 100,
    missingBones: [],
    contacts: [makeInterval("left", 0, 0.3, 0, 30)],
    metrics: makeMetrics(),
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    clipLoop: true,
    rootMotionDetected: "root-motion",
    penetrationM: null,
    penetrationTimeRange: null,
    maxRootHorizontalAccelerationMps2: 1,
    maxRootStepSpeedMps: 1,
    comMeanHeightM: 1,
    outsideSupportLowSpeedS: 0,
    outsideSupportRange: null,
    comBoneCount: 5,
    slipAvailable: true,
    invalidSamples: false,
    soleMethod: { left: "skinned-vertices", right: "skinned-vertices" },
    ...overrides,
  };
}

describe("analysis warnings", () => {
  it("emits nothing for a healthy root-motion analysis", () => {
    expect(buildWarnings(warningInput())).toEqual([]);
  });

  it("reports optional and required missing bones with different severities", () => {
    const optional = buildWarnings(warningInput({ missingBones: ["leftToe"] }));
    expect(optional[0]?.code).toBe("missing-bones");
    expect(optional[0]?.severity).toBe("warn");
    const required = buildWarnings(warningInput({ missingBones: ["root"] }));
    expect(required[0]?.code).toBe("missing-bones");
    expect(required[0]?.severity).toBe("error");
  });

  it("reports localized penetration with a time range", () => {
    const warnings = buildWarnings(warningInput({ penetrationM: -0.06, penetrationTimeRange: [0.5, 0.6] }));
    const penetration = warnings.find((warning) => warning.code === "foot-penetration");
    expect(penetration).toBeDefined();
    expect(penetration?.timeRange).toEqual([0.5, 0.6]);
  });

  it("uses the configured penetration threshold", () => {
    const reported = buildWarnings(
      warningInput({
        penetrationM: -0.03,
        settings: { ...createDefaultAnalysisSettings(), penetrationToleranceM: 0.02 },
      }),
    );
    expect(reported.some((warning) => warning.code === "foot-penetration")).toBe(true);
    const relaxed = buildWarnings(
      warningInput({
        penetrationM: -0.03,
        settings: { ...createDefaultAnalysisSettings(), penetrationToleranceM: 0.05 },
      }),
    );
    expect(relaxed.some((warning) => warning.code === "foot-penetration")).toBe(false);
  });

  it("cross-checks slip with the configured and project thresholds", () => {
    const warnings = buildWarnings(
      warningInput({
        contacts: [makeInterval("left", 0, 0.3, 0, 30, { slipDistanceM: 0.2 })],
        tuning: { ...createDefaultTuningSettings(), slipLimitM: 0.1 },
      }),
    );
    const slip = warnings.find((warning) => warning.code === "contact-slip");
    expect(slip).toBeDefined();
    expect(slip?.detail ?? "").toContain("project slip limit");
  });

  it("flags high friction against the project static friction", () => {
    const warnings = buildWarnings(
      warningInput({
        metrics: makeMetrics({ force: { maxFrictionRequiredGrounded: 1.4 } }),
        tuning: { ...createDefaultTuningSettings(), muStatic: 1 },
      }),
    );
    expect(warnings.some((warning) => warning.code === "friction-high")).toBe(true);
  });

  it("flags root motion that disagrees with the foot-derived speed", () => {
    const warnings = buildWarnings(
      warningInput({
        metrics: makeMetrics({
          root: { meanSpeedMps: 0.5 },
          gait: { strideLengthM: 1, cycleFrequencyCpm: 120 },
        }),
      }),
    );
    const mismatch = warnings.find((warning) => warning.code === "root-motion-mismatch");
    expect(mismatch).toBeDefined();
  });

  it("relaxes balance and friction warnings for one-shot transitions", () => {
    const warnings = buildWarnings(
      warningInput({
        clipLoop: false,
        rootMotionDetected: "in-place",
        outsideSupportLowSpeedS: 0.5,
        outsideSupportRange: [0.2, 0.7],
        metrics: makeMetrics({ force: { maxFrictionRequiredGrounded: 2 } }),
      }),
    );
    expect(warnings.some((warning) => warning.code === "com-outside-support")).toBe(false);
    expect(warnings.some((warning) => warning.code === "friction-high")).toBe(false);
    expect(warnings.find((warning) => warning.code === "in-place-clip")?.message).toContain("transition");
  });

  it("sorts warnings in the review order", () => {
    const warnings = buildWarnings(
      warningInput({
        missingBones: ["leftToe"],
        contacts: [],
        penetrationM: -0.1,
        maxRootHorizontalAccelerationMps2: 30,
      }),
    );
    const indices = warnings.map((warning) => SPEC_CODES.indexOf(warning.code));
    const sorted = [...indices].sort((a, b) => a - b);
    expect(indices).toEqual(sorted);
  });

  it("can produce every warning code in the specification", () => {
    const codes = new Set<AnalysisWarningCode>();
    const collect = (input: WarningInput): void => {
      for (const warning of buildWarnings(input)) codes.add(warning.code);
    };
    collect(warningInput({ missingBones: ["root", "leftToe"] }));
    collect(warningInput({ contacts: [] }));
    collect(warningInput({ penetrationM: -0.2, penetrationTimeRange: [0.1, 0.2] }));
    collect(warningInput({ contacts: [makeInterval("left", 0, 0.3, 0, 30, { slipDistanceM: 0.3 })] }));
    collect(warningInput({ outsideSupportLowSpeedS: 0.5, outsideSupportRange: [0.2, 0.7] }));
    collect(warningInput({ maxRootHorizontalAccelerationMps2: 30 }));
    collect(warningInput({ metrics: makeMetrics({ force: { maxFrictionRequiredGrounded: 2 } }) }));
    collect(warningInput({ durationS: 0.2, sampleCount: 21 }));
    collect(warningInput({ rootMotionDetected: "in-place" }));
    collect(
      warningInput({
        metrics: makeMetrics({ root: { meanSpeedMps: 0.5 }, gait: { strideLengthM: 1, cycleFrequencyCpm: 120 } }),
      }),
    );
    collect(warningInput({ maxRootStepSpeedMps: 30 }));
    collect(warningInput({ comMeanHeightM: 0.01 }));
    collect(warningInput({ comBoneCount: 1 }));
    const missing = SPEC_CODES.filter((code) => !codes.has(code));
    expect(missing).toEqual([]);
  });
});
