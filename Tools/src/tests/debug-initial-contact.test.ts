import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { computeInitialContactDecals } from "../core/debug/initialContact";
import { footprintLengthForModel, InitialContactDecalPreview } from "../core/render/initialContactDecals";
import { projectMeshTriangles } from "../core/render/contactFootprintProjection";
import type { AnalysisResult } from "../types/analysis";
import { makeInterval, makeSeries } from "./analysis-fixtures";

function placeFoot(
  series: ReturnType<typeof makeSeries>,
  foot: "left" | "right",
  index: number,
  x: number,
  y: number,
  z = 0,
): void {
  const positions = series.feet[foot].position;
  positions[index * 3] = x;
  positions[index * 3 + 1] = y;
  positions[index * 3 + 2] = z;
}

describe("contact projection decals", () => {
  it("returns no decals without an analysis", () => {
    expect(computeInitialContactDecals(null)).toEqual([]);
  });

  it("returns every real touchdown in playback order and skips loop continuations", () => {
    const series = makeSeries(11, 10);
    placeFoot(series, "left", 1, 1, -0.2);
    placeFoot(series, "right", 2, 1.2, 0.25);
    placeFoot(series, "left", 3, 1.5, -0.4);
    series.rootYaw[1] = 0.25;
    series.rootYaw[2] = -0.1;
    const analysis: Pick<AnalysisResult, "contacts" | "series"> = {
      series,
      contacts: [
        makeInterval("left", 0.3, 0.7, 3, 7),
        makeInterval("right", 0.2, 0.4, 2, 4),
        makeInterval("left", 0.1, 0.2, 1, 2),
        makeInterval("right", 0, 0.05, 0, 1, { loopWrapGroup: "loop-right", loopWrapContinuation: true }),
      ],
    };
    const decals = computeInitialContactDecals(analysis);
    expect(decals.map((decal) => decal.foot)).toEqual(["left", "right", "left"]);
    expect(decals.map((decal) => decal.contactIndex)).toEqual([0, 0, 1]);
    expect(decals[0]?.startTime).toBeCloseTo(0.1);
    expect(decals[0]?.position[0]).toBeCloseTo(1);
    expect(decals[0]?.position[1]).toBeCloseTo(-0.2);
    expect(decals[0]?.yawRad).toBeCloseTo(0.25);
    expect(decals[1]?.position[0]).toBeCloseTo(1.2);
    expect(decals[2]?.position[0]).toBeCloseTo(1.5);
  });

  it("keeps one footprint for a loop-wrapped plant and carries it across the seam", () => {
    const series = makeSeries(11, 10);
    placeFoot(series, "left", 0, 0.2, 0);
    placeFoot(series, "left", 8, 0.8, 0);
    const analysis: Pick<AnalysisResult, "contacts" | "series"> = {
      series,
      contacts: [
        makeInterval("left", 0, 0.2, 0, 2, {
          loopWrapGroup: "loop-left",
          loopWrapContinuation: true,
        }),
        makeInterval("left", 0.8, 1, 8, 10, { loopWrapGroup: "loop-left" }),
      ],
    };
    const decals = computeInitialContactDecals(analysis);
    expect(decals).toHaveLength(1);
    expect(decals[0]?.startTime).toBeCloseTo(0.8);
    expect(decals[0]?.position[0]).toBeCloseTo(0.8);
    expect(decals[0]?.seamEndTime).toBeCloseTo(0.2);
    expect(decals[0]?.cycleDurationS).toBeCloseTo(1);
  });

  it("shows the carried footprint at the loop start and hides it during swing", () => {
    const series = makeSeries(11, 10);
    placeFoot(series, "left", 0, 0.2, 0);
    placeFoot(series, "right", 4, 0.4, 0.1);
    placeFoot(series, "left", 8, 0.8, 0);
    const analysis: Pick<AnalysisResult, "contacts" | "series"> = {
      series,
      contacts: [
        makeInterval("left", 0, 0.2, 0, 2, {
          loopWrapGroup: "loop-left",
          loopWrapContinuation: true,
        }),
        makeInterval("right", 0.4, 0.5, 4, 5),
        makeInterval("left", 0.8, 1, 8, 10, { loopWrapGroup: "loop-left" }),
      ],
    };
    const preview = new InitialContactDecalPreview();
    const decalGroup = (): THREE.Group => preview.group.children[0] as THREE.Group;
    const left = (): THREE.Mesh => decalGroup().getObjectByName("contact-decal-left-0") as THREE.Mesh;
    const right = (): THREE.Mesh => decalGroup().getObjectByName("contact-decal-right-0") as THREE.Mesh;
    // One 1 m/s floor for a 1 s clip: a wrapped interval crosses the seam when the target time is
    // behind the tail touchdown.
    const travel = (fromTime: number, toTime: number): [number, number] => {
      let span = toTime - fromTime;
      if (span < 0) span += 1;
      return [span, 0];
    };

    // The wrapped plant is already grounded at t = 0. Its one footprint is the tail touchdown
    // at 0.8 m carried by 0.2 s of ground travel, not a new stamp at the clip-start foot position.
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0, groundTravelBetween: travel });
    expect(preview.group.visible).toBe(true);
    expect(decalGroup().getObjectByName("contact-decal-left-0-seam")).toBeUndefined();
    expect(left().visible).toBe(true);
    expect(left().position.x).toBeCloseTo(1, 6);
    expect(right().visible).toBe(false);

    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.1, groundTravelBetween: travel });
    expect(left().visible).toBe(true);
    expect(left().position.x).toBeCloseTo(1.1, 6);
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.25, groundTravelBetween: travel });
    expect(left().visible).toBe(false);
    expect(right().visible).toBe(false);

    // The next contact is revealed only at its own touchdown; the wrapped plant is visible again
    // at its real tail touchdown, not as a second seam stamp.
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.45, groundTravelBetween: travel });
    expect(right().visible).toBe(true);
    expect(left().visible).toBe(false);
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.85, groundTravelBetween: travel });
    expect(left().visible).toBe(true);
    expect(left().position.x).toBeCloseTo(0.85, 6);
    preview.dispose();
  });

  it("prefers the shared ground track so a stamp stays on the same floor speck", () => {
    const series = makeSeries(11, 10);
    placeFoot(series, "left", 8, 0.8, 0);
    const analysis: Pick<AnalysisResult, "contacts" | "series"> = {
      series,
      contacts: [makeInterval("left", 0.8, 1, 8, 10)],
    };
    const preview = new InitialContactDecalPreview();
    const left = (): THREE.Mesh => (preview.group.children[0] as THREE.Group).getObjectByName("contact-decal-left-0") as THREE.Mesh;
    preview.update(true, analysis, {
      modelHeightM: 1.8,
      time: 0.95,
      groundTravelBetween: () => [0.3, -0.1],
    });
    expect(left().position.x).toBeCloseTo(1.1, 6);
    expect(left().position.y).toBeCloseTo(-0.1, 6);
    preview.dispose();
  });

  it("omits a foot that never contacts the ground", () => {
    const series = makeSeries(5, 10);
    const decals = computeInitialContactDecals({
      series,
      contacts: [makeInterval("right", 0.1, 0.2, 0, 1)],
    });
    expect(decals.map((decal) => decal.foot)).toEqual(["right"]);
  });

  it("clamps an out-of-range contact index to the last sample", () => {
    const series = makeSeries(4, 10);
    placeFoot(series, "left", 3, 2, 3);
    const decals = computeInitialContactDecals({
      series,
      contacts: [makeInterval("left", 0, 0.1, 99, 99)],
    });
    expect(decals[0]?.position).toEqual([2, 3, 0]);
  });

  it("clamps the fallback footprint length to a readable range", () => {
    expect(footprintLengthForModel(null)).toBeCloseTo(0.306);
    expect(footprintLengthForModel(0.1)).toBeCloseTo(0.08);
    expect(footprintLengthForModel(10)).toBeCloseTo(0.45);
  });

  it("moves each stamp by the ground travel since its own touchdown", () => {
    const series = makeSeries(11, 10);
    placeFoot(series, "left", 1, 1, -0.2);
    placeFoot(series, "right", 2, 1.2, 0.25);
    series.rootYaw[1] = 0.25;
    const analysis: Pick<AnalysisResult, "contacts" | "series"> = {
      series,
      contacts: [
        makeInterval("left", 0.1, 0.2, 1, 2),
        makeInterval("right", 0.2, 0.4, 2, 4),
      ],
    };
    const preview = new InitialContactDecalPreview();
    const travel = (fromTime: number, toTime: number): [number, number] => [
      3 * (toTime - fromTime),
      -2 * (toTime - fromTime),
    ];
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.15, groundTravelBetween: travel });
    expect(preview.group.children).toHaveLength(1);
    const decalGroup = preview.group.children[0] as THREE.Group;
    expect(decalGroup.children).toHaveLength(2);
    expect(decalGroup.position.x).toBeCloseTo(0);
    expect(decalGroup.position.y).toBeCloseTo(0);
    const left = decalGroup.getObjectByName("contact-decal-left-0") as THREE.Mesh;
    expect(left).toBeInstanceOf(THREE.Mesh);
    expect(left.visible).toBe(true);
    expect(left.position.x).toBeCloseTo(1.15);
    expect(left.position.y).toBeCloseTo(-0.3);
    expect(left.position.z).toBeCloseTo(0.0012);
    expect(left.rotation.z).toBeCloseTo(0.25);
    expect((left.material as THREE.MeshBasicMaterial).color.getHex()).toBe(0x35c4d7);
    const right = decalGroup.getObjectByName("contact-decal-right-0") as THREE.Mesh;
    expect(right.visible).toBe(false);
    expect((right.material as THREE.MeshBasicMaterial).color.getHex()).toBe(0xf08a3c);

    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.25, groundTravelBetween: travel });
    expect(left.visible).toBe(true);
    expect(right.visible).toBe(true);
    expect(left.position.x).toBeCloseTo(1.45);
    expect(left.position.y).toBeCloseTo(-0.5);
    expect(right.position.x).toBeCloseTo(1.35);
    expect(right.position.y).toBeCloseTo(0.15);

    preview.update(false, analysis, { time: 0.25 });
    expect(preview.group.visible).toBe(false);
    preview.dispose();
  });

  it("keeps stamp positions stable when scrubbing backward and forward", () => {
    const series = makeSeries(11, 10);
    placeFoot(series, "left", 1, 1, -0.2);
    const analysis: Pick<AnalysisResult, "contacts" | "series"> = {
      series,
      contacts: [makeInterval("left", 0.1, 0.2, 1, 2)],
    };
    const preview = new InitialContactDecalPreview();
    const travel = (fromTime: number, toTime: number): [number, number] => [toTime - fromTime, 0];
    const leftOf = (): THREE.Mesh => {
      const group = preview.group.children[0] as THREE.Group;
      return group.getObjectByName("contact-decal-left-0") as THREE.Mesh;
    };
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.5, groundTravelBetween: travel });
    expect(leftOf().position.x).toBeCloseTo(1.4);
    // Seeking before the touchdown hides the stamp; it does not reset or re-stamp it.
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.05, groundTravelBetween: travel });
    expect(leftOf().visible).toBe(false);
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.3, groundTravelBetween: travel });
    expect(leftOf().visible).toBe(true);
    expect(leftOf().position.x).toBeCloseTo(1.2);
    // A backward scrub within the contact returns to the same position, not to the base.
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.15, groundTravelBetween: travel });
    expect(leftOf().position.x).toBeCloseTo(1.05);
    preview.dispose();
  });

  it("keeps a stamp fixed when the clip has no CBL ground track", () => {
    const series = makeSeries(11, 10);
    placeFoot(series, "left", 1, 1, -0.2);
    const analysis: Pick<AnalysisResult, "contacts" | "series"> = {
      series,
      contacts: [
        // A treadmill pin must not drag the stamp. Without authored rows the preview has no CBL
        // replay track, so the fixed floor keeps the touchdown footprint where it landed.
        makeInterval("left", 0.1, 0.2, 1, 2, { pinValid: true, pinVelocity: [-3, 2] }),
      ],
    };
    const preview = new InitialContactDecalPreview();
    const decalGroup = (): THREE.Group => preview.group.children[0] as THREE.Group;
    const left = (): THREE.Mesh => decalGroup().getObjectByName("contact-decal-left-0") as THREE.Mesh;
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.2 });
    expect(left().position.x).toBeCloseTo(1, 6);
    expect(left().position.y).toBeCloseTo(-0.2, 6);
    preview.update(true, analysis, { modelHeightM: 1.8, time: 0.9 });
    expect(left().position.x).toBeCloseTo(1, 6);
    expect(left().position.y).toBeCloseTo(-0.2, 6);
    preview.dispose();
  });

  it("rebuilds when the analysis changes and clears when it is missing", () => {
    const series = makeSeries(5, 10);
    placeFoot(series, "left", 0, 0, 0);
    const first: Pick<AnalysisResult, "contacts" | "series"> = {
      series,
      contacts: [makeInterval("left", 0, 0.1, 0, 1)],
    };
    const preview = new InitialContactDecalPreview();
    preview.update(true, first, 1.8);
    const decalGroup = preview.group.children[0] as THREE.Group;
    expect(decalGroup.children).toHaveLength(1);
    preview.update(true, { series, contacts: [] }, 1.8);
    expect(decalGroup.children).toHaveLength(0);
    expect(preview.group.visible).toBe(false);
    preview.dispose();
  });
});

describe("posed foot projection data", () => {
  it("projects selected mesh triangles onto the ground plane", () => {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.Float32BufferAttribute([
      0, 0, 1,
      1, 0, 1,
      0, 0.5, 1,
      5, 5, 1,
    ], 3));
    const material = new THREE.MeshBasicMaterial();
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.set(2, 3, 0);
    mesh.updateMatrixWorld(true);
    const projection = projectMeshTriangles(mesh, [0, 1, 2], [0, 1, 2]);
    expect(projection.triangleCount).toBe(1);
    expect(projection.minX).toBeCloseTo(2);
    expect(projection.maxX).toBeCloseTo(3);
    expect(projection.minY).toBeCloseTo(3);
    expect(projection.maxY).toBeCloseTo(3.5);
    expect(Array.from(projection.triangles)).toEqual([2, 3, 3, 3, 2, 3.5]);
    geometry.dispose();
    material.dispose();
  });
});