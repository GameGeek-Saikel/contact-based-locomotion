import { describe, expect, it } from "vitest";
import {
  clampNumber,
  formatFieldValue,
  formatRangeHint,
  parseNumberText,
  stepValue,
} from "./controlsUtils";

describe("parseNumberText", () => {
  it("accepts values inside the range", () => {
    expect(parseNumberText("0.25", { min: 0, max: 1, unit: "" })).toEqual({ ok: true, value: 0.25 });
  });

  it("rejects empty and non-numeric input", () => {
    expect(parseNumberText("   ", { min: 0, max: 1 })).toEqual({ ok: false, error: "Enter a numeric value." });
    expect(parseNumberText("abc", { min: 0, max: 1 })).toEqual({ ok: false, error: "Enter a finite number." });
  });

  it("rejects out-of-range values and names the unit", () => {
    const result = parseNumberText("9", { min: 0, max: 1, unit: "m/s" });
    expect(result.ok).toBe(false);
    if (!result.ok) expect(result.error).toContain("0 to 1 m/s");
  });

  it("rejects fractional input for integer parameters", () => {
    expect(parseNumberText("2.5", { min: 1, max: 4, integer: true })).toEqual({
      ok: false, error: "This parameter must be an integer.",
    });
  });
});

describe("formatFieldValue", () => {
  it("formats to the requested precision without trailing zeros", () => {
    expect(formatFieldValue(0.5, 3)).toBe("0.5");
    expect(formatFieldValue(2, 0)).toBe("2");
    expect(formatFieldValue(1.23456, 2)).toBe("1.23");
    expect(formatFieldValue(null, 2)).toBe("");
  });
});

describe("stepValue", () => {
  it("steps by one unit and by ten when coarse", () => {
    expect(stepValue(0.8, 0.1, 1, false, 2)).toBe(0.9);
    expect(stepValue(0.8, 0.1, 1, true, 2)).toBe(1.8);
    expect(stepValue(0.1, 0.05, -1, false, 2)).toBe(0.05);
  });
});

describe("formatRangeHint", () => {
  it("includes the range, unit, and step", () => {
    expect(formatRangeHint({ min: 0, max: 1, unit: "m" }, 0.05)).toBe("Range 0–1 m, step 0.05");
    expect(formatRangeHint({ min: -1, max: 1 }, 0.1)).toBe("Range -1–1, step 0.1");
  });
});

describe("clampNumber", () => {
  it("clamps into the interval", () => {
    expect(clampNumber(5, 0, 1)).toBe(1);
    expect(clampNumber(-5, 0, 1)).toBe(0);
    expect(clampNumber(0.5, 0, 1)).toBe(0.5);
  });
});
