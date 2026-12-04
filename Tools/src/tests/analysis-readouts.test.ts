import { describe, expect, it } from "vitest";
import { buildReadouts, type ReadoutContext } from "../core/analysis/readouts";
import type { MetricReadout } from "../types/analysis";
import { makeMetrics } from "./analysis-fixtures";

const GROUP_ORDER: readonly MetricReadout["group"][] = [
  "Root motion",
  "Contact",
  "Gait",
  "Foot",
  "Center of mass",
  "Force estimate",
  "Jump",
];

function context(overrides: Partial<ReadoutContext> = {}): ReadoutContext {
  return {
    metrics: makeMetrics(),
    strideNote: null,
    slipNote: null,
    supportNote: null,
    jumpNote: "No jump detected.",
    strideIsEstimate: false,
    forceNote: "Note: estimate.",
    ...overrides,
  };
}

describe("metric readouts", () => {
  it("has stable ids, readable labels, and definitions", () => {
    const rows = buildReadouts(context());
    const ids = new Set<string>();
    for (const row of rows) {
      expect(row.id.length).toBeGreaterThan(0);
      expect(ids.has(row.id)).toBe(false);
      ids.add(row.id);
      expect(row.label.length).toBeGreaterThan(0);
      expect(row.definition.length).toBeGreaterThan(8);
      expect(GROUP_ORDER).toContain(row.group);
    }
    expect(ids.size).toBeGreaterThan(30);
  });

  it("keeps the display order grouped from root motion to jump", () => {
    const rows = buildReadouts(context());
    let previous = 0;
    for (const row of rows) {
      const index = GROUP_ORDER.indexOf(row.group);
      expect(index).toBeGreaterThanOrEqual(previous);
      previous = index;
    }
    expect(rows[0]?.id).toBe("root.duration");
    expect(rows[rows.length - 1]?.id).toBe("jump.takeoffSpeed");
  });

  it("shows N/A for null metrics and carries the reason in the note", () => {
    const configured = context({
      strideNote: "stride reason",
      slipNote: "slip reason",
      supportNote: "support reason",
      jumpNote: "jump reason",
    });
    const rows = buildReadouts(configured);
    const byId = new Map(rows.map((row) => [row.id, row]));
    for (const row of rows) {
      if (row.value === null) expect(row.display).toBe("N/A");
      else expect(row.display).not.toBe("N/A");
    }
    expect(byId.get("gait.strideLength")?.note).toBe("stride reason");
    expect(byId.get("foot.maxSlip")?.note).toBe("slip reason");
    expect(byId.get("com.outsideSupport")?.note).toBe("support reason");
    expect(byId.get("jump.height")?.note).toBe("jump reason");
    expect(byId.get("jump.detected")?.display).toBe("Not detected");
    expect(byId.get("jump.detected")?.value).toBe(0);
  });

  it("formats ratios as percentages and keeps the raw value for sorting", () => {
    const rows = buildReadouts(
      context({ metrics: makeMetrics({ contact: { leftStanceRatio: 0.5, groundedRatio: 0.75 } }) }),
    );
    const stance = rows.find((row) => row.id === "contact.leftStanceRatio");
    expect(stance?.display).toBe("50.0%");
    expect(stance?.value).toBeCloseTo(0.5, 8);
    expect(rows.find((row) => row.id === "contact.groundedRatio")?.display).toBe("75.0%");
  });

  it("labels force rows as estimates", () => {
    const rows = buildReadouts(
      context({ metrics: makeMetrics({ force: { maxVerticalGrfN: 800, meanVerticalGrfN: 760.5 } }) }),
    );
    const vertical = rows.find((row) => row.id === "force.maxVerticalGrf");
    expect(vertical?.display).toBe("800.0 N");
    expect(vertical?.note ?? "").toContain("estimate");
    expect(vertical?.definition).toContain("estimate");
  });

  it("marks an in-place stride as an estimate", () => {
    const rows = buildReadouts(
      context({
        metrics: makeMetrics({ gait: { strideLengthM: 1.2, stepLengthM: 0.6, strideSource: "in-place-estimate" } }),
        strideIsEstimate: true,
      }),
    );
    const stride = rows.find((row) => row.id === "gait.strideLength");
    expect(stride?.display).toBe("1.200 m");
    expect(stride?.note ?? "").toContain("estimate");
  });

  it("reports a detected jump with times, height, and speed", () => {
    const rows = buildReadouts(
      context({
        metrics: makeMetrics({
          jump: {
            detected: true,
            takeoffTimeS: 0.2,
            landTimeS: 0.5,
            flightTimeS: 0.3,
            peakComHeightM: 1.3,
            jumpHeightM: 0.3,
            takeoffSpeedMps: 1.4715,
          },
        }),
      }),
    );
    const byId = new Map(rows.map((row) => [row.id, row]));
    expect(byId.get("jump.detected")?.display).toBe("Detected");
    expect(byId.get("jump.flightTime")?.display).toBe("0.300 s");
    expect(byId.get("jump.height")?.value).toBeCloseTo(0.3, 8);
    expect(byId.get("jump.takeoffSpeed")?.note ?? "").toContain("Estimate");
  });
});
