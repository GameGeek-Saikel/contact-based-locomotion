import { describe, expect, it } from "vitest";
import { estimateContactPatchVelocity } from "../core/analysis/slip";

/** Build packed sole points from a centroid path and a set of rotating local offsets. */
function packedSole(
  sampleCount: number,
  offsets: ReadonlyArray<readonly [number, number]>,
  centroid: (index: number) => readonly [number, number],
  angle: (index: number) => number,
): Float32Array {
  const packed = new Float32Array(sampleCount * offsets.length * 3);
  for (let index = 0; index < sampleCount; index += 1) {
    const [centerX, centerY] = centroid(index);
    const cos = Math.cos(angle(index));
    const sin = Math.sin(angle(index));
    for (let point = 0; point < offsets.length; point += 1) {
      const offset = offsets[point] as readonly [number, number];
      const base = (index * offsets.length + point) * 3;
      packed[base] = centerX + offset[0] * cos - offset[1] * sin;
      packed[base + 1] = centerY + offset[0] * sin + offset[1] * cos;
      packed[base + 2] = 0;
    }
  }
  return packed;
}

describe("contact patch velocity", () => {
  it("recovers the centroid translation while the sole rotates", () => {
    const dt = 0.1;
    const sampleCount = 11;
    const offsets = [[0.12, 0.03], [0.12, -0.03], [-0.08, 0.04], [-0.08, -0.04]] as const;
    const solePoints = packedSole(
      sampleCount,
      offsets,
      (index) => [1.2 - 1.2 * index * dt, -0.4 + 0.15 * index * dt],
      (index) => index * 0.2,
    );
    const estimate = estimateContactPatchVelocity({
      solePoints,
      pointCount: offsets.length,
      range: { startIndex: 0, endIndex: sampleCount - 1 },
      dt,
    });
    expect(estimate.velocity).not.toBeNull();
    expect(estimate.velocity?.x).toBeCloseTo(-1.2, 1);
    expect(estimate.velocity?.y).toBeCloseTo(0.15, 1);
    expect(estimate.residualMps ?? 1).toBeLessThan(0.2);
  });

  it("rejects a contact with too few frames", () => {
    const solePoints = new Float32Array(2 * 2 * 3);
    const estimate = estimateContactPatchVelocity({
      solePoints,
      pointCount: 2,
      range: { startIndex: 0, endIndex: 1 },
      dt: 0.1,
    });
    expect(estimate.velocity).toBeNull();
    expect(estimate.reason).not.toBeNull();
  });
});
