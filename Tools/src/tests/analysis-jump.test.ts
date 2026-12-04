import { describe, expect, it } from "vitest";
import { detectJump, MIN_AIRBORNE_S, MIN_COM_RISE_M, noJumpMetrics } from "../core/analysis/jump";

const DT = 0.01;
const SAMPLES = 101;
const GRAVITY = 9.81;

function times(): Float32Array {
  const result = new Float32Array(SAMPLES);
  for (let index = 0; index < SAMPLES; index += 1) result[index] = index * DT;
  return result;
}

function comPosition(grounded: Uint8Array, airborneStart: number, airborneEnd: number): Float32Array {
  const result = new Float32Array(SAMPLES * 3);
  for (let index = 0; index < SAMPLES; index += 1) {
    result[index * 3 + 2] = grounded[index] === 1 ? 1 : 1;
  }
  const peakTime = ((airborneStart + airborneEnd) / 2) * DT;
  const peakHeight = 1.3;
  for (let index = airborneStart; index <= airborneEnd; index += 1) {
    const time = index * DT;
    result[index * 3 + 2] = peakHeight - 0.5 * GRAVITY * (time - peakTime) ** 2;
  }
  return result;
}

function groundedFlags(airborneStart: number, airborneEnd: number): Uint8Array {
  const flags = new Uint8Array(SAMPLES);
  for (let index = 0; index < SAMPLES; index += 1) {
    flags[index] = index >= airborneStart && index <= airborneEnd ? 0 : 1;
  }
  return flags;
}

describe("jump identification", () => {
  it("identifies a jump from a long airborne segment with a COM rise", () => {
    const grounded = groundedFlags(21, 50);
    const jump = detectJump({
      times: times(),
      comPosition: comPosition(grounded, 21, 50),
      grounded,
      gravityMps2: GRAVITY,
    });
    expect(jump.detected).toBe(true);
    expect(jump.takeoffTimeS).toBeCloseTo(0.21, 6);
    expect(jump.landTimeS).toBeCloseTo(0.5, 6);
    expect(jump.flightTimeS).toBeCloseTo(0.29, 6);
    expect(jump.peakComHeightM).toBeCloseTo(1.3, 2);
    expect(jump.jumpHeightM).toBeCloseTo(0.3, 2);
    expect(jump.takeoffSpeedMps).toBeCloseTo((GRAVITY * 0.29) / 2, 6);
  });

  it("rejects an airborne segment shorter than the threshold", () => {
    const grounded = groundedFlags(21, 28);
    const jump = detectJump({
      times: times(),
      comPosition: comPosition(grounded, 21, 28),
      grounded,
      gravityMps2: GRAVITY,
    });
    expect(jump.detected).toBe(false);
    expect((28 - 21) * DT).toBeLessThan(MIN_AIRBORNE_S);
  });

  it("rejects a flight without enough COM rise", () => {
    const grounded = groundedFlags(21, 50);
    const flat = new Float32Array(SAMPLES * 3);
    for (let index = 0; index < SAMPLES; index += 1) flat[index * 3 + 2] = 1;
    const jump = detectJump({ times: times(), comPosition: flat, grounded, gravityMps2: GRAVITY });
    expect(jump.detected).toBe(false);
    expect(MIN_COM_RISE_M).toBeGreaterThan(0);
  });

  it("rejects an airborne run at the end of the clip without a landing", () => {
    const grounded = groundedFlags(60, 100);
    const jump = detectJump({
      times: times(),
      comPosition: comPosition(grounded, 60, 100),
      grounded,
      gravityMps2: GRAVITY,
    });
    expect(jump.detected).toBe(false);
  });

  it("returns all-null metrics when no jump exists", () => {
    const jump = detectJump({
      times: times(),
      comPosition: new Float32Array(SAMPLES * 3),
      grounded: new Uint8Array(SAMPLES).fill(1),
      gravityMps2: GRAVITY,
    });
    expect(jump).toEqual(noJumpMetrics());
  });
});
