import { describe, expect, it } from "vitest";
import { computeComHeight, computeComKinematics, weightedMeanPoint, computeComSeries } from "../core/analysis/com";
import {
  computeForceMetrics,
  computeForceSeries,
  gravityVector,
  groundReactionForce,
  requiredFriction,
} from "../core/analysis/force";

describe("center of mass", () => {
  it("weights and renormalizes the bone points", () => {
    const position = weightedMeanPoint(
      [
        { x: 0, y: 1, z: 0, weight: 0.2 },
        { x: 1, y: 3, z: 0, weight: 0.6 },
      ],
      [9, 9, 9],
    );
    expect(position[0]).toBeCloseTo(0.75, 8);
    expect(position[1]).toBeCloseTo(2.5, 8);
    expect(position[2]).toBeCloseTo(0, 8);
  });

  it("falls back when no weight is available", () => {
    expect(weightedMeanPoint([], [1, 2, 3])).toEqual([1, 2, 3]);
  });

  it("computes a weighted COM series", () => {
    const samples = 3;
    const first = new Float32Array([0, 0, 0, 1, 1, 1, 2, 2, 2]);
    const second = new Float32Array([2, 2, 2, 2, 2, 2, 2, 2, 2]);
    const com = computeComSeries([{ weight: 0.5, positions: first }, { weight: 0.5, positions: second }], samples);
    expect(Array.from(com)).toEqual([1, 1, 1, 1.5, 1.5, 1.5, 2, 2, 2]);
  });

  it("derives acceleration with a central difference for a quadratic path", () => {
    const samples = 21;
    const dt = 0.1;
    const positions = new Float32Array(samples * 3);
    for (let index = 0; index < samples; index += 1) {
      const time = index * dt;
      positions[index * 3] = time * time;
      positions[index * 3 + 1] = 1.5;
    }
    const kinematics = computeComKinematics(positions, dt, 1);
    expect(kinematics.velocity[10 * 3]).toBeCloseTo(2.0, 6);
    expect(kinematics.acceleration[10 * 3]).toBeCloseTo(2.0, 4);
  });

  it("reports the vertical COM range", () => {
    const positions = new Float32Array([0, 0, 1, 0, 0, 1.4, 0, 0, 1.2]);
    const height = computeComHeight(positions);
    expect(height.minM).toBeCloseTo(1, 8);
    expect(height.maxM).toBeCloseTo(1.4, 5);
    expect(height.meanM).toBeCloseTo(1.2, 5);
  });
});

describe("estimated ground reaction force", () => {
  it("uses m * (a - g) with a Z-up gravity vector", () => {
    expect(gravityVector(9.81)).toEqual([0, 0, -9.81]);
    const force = groundReactionForce([1, 0, 0], 80, 9.81);
    expect(force[0]).toBeCloseTo(80, 8);
    expect(force[1]).toBeCloseTo(0, 8);
    expect(force[2]).toBeCloseTo(784.8, 8);
  });

  it("derives the required friction coefficient on the CBL plant load", () => {
    expect(requiredFriction([80, 0, 784.8], 800)).toBeCloseTo(80 / 800, 8);
    expect(requiredFriction([0, 0, 784.8], 800)).toBe(0);
    // Double support halves each plant's load, so the same horizontal force doubles the demand.
    expect(requiredFriction([80, 0, 784.8], 400)).toBeCloseTo(80 / 400, 8);
  });

  it("keeps airborne samples at zero force", () => {
    const acceleration = new Float32Array([1, 0, 0, 5, 0, 0]);
    const grounded = new Uint8Array([1, 0]);
    const groundedFeet = new Uint8Array([1, 0]);
    const series = computeForceSeries(acceleration, 2, 80, 9.81, grounded, groundedFeet);
    expect(series.grf[0]).toBeCloseTo(80, 8);
    expect(series.grf[2]).toBeCloseTo(784.8, 2);
    expect(series.grf[3]).toBe(0);
    expect(series.frictionRequired[1]).toBe(0);
  });

  it("returns N/A force metrics when nothing is grounded", () => {
    const metrics = computeForceMetrics(new Float32Array(6), new Float32Array(2), new Uint8Array(2), 2);
    expect(metrics.maxVerticalGrfN).toBeNull();
    expect(metrics.meanVerticalGrfN).toBeNull();
    expect(metrics.maxFrictionRequiredGrounded).toBeNull();
  });
});
