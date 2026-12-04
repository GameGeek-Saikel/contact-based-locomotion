import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { buildFootMeshParts, projectFootParts } from "../core/render/contactFootprintProjection";
import type { RigMapping } from "../types/rig";

function mapping(leftFoot: string, leftToe: string | null): RigMapping {
  return {
    root: { bone: null, confidence: "high", source: "unmapped", reason: "", candidates: [] },
    hips: { bone: null, confidence: "high", source: "unmapped", reason: "", candidates: [] },
    leftFoot: { bone: leftFoot, confidence: "high", source: "manual", reason: "", candidates: [] },
    rightFoot: { bone: null, confidence: "high", source: "unmapped", reason: "", candidates: [] },
    leftToe: { bone: leftToe, confidence: "high", source: "manual", reason: "", candidates: [] },
    rightToe: { bone: null, confidence: "high", source: "unmapped", reason: "", candidates: [] },
  };
}

describe("foot mesh projection selection", () => {
  it("selects triangles weighted to the mapped foot and projects them", () => {
    const root = new THREE.Group();
    const foot = new THREE.Bone();
    foot.name = "foot_l";
    const toe = new THREE.Bone();
    toe.name = "toe_l";
    toe.position.set(0, 0.2, 0);
    foot.add(toe);
    root.add(foot);
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.Float32BufferAttribute([
      -0.1, -0.2, 0,
      0.1, -0.2, 0,
      0.1, 0.2, 0,
      -0.1, 0.2, 0,
    ], 3));
    geometry.setAttribute("skinIndex", new THREE.Uint16BufferAttribute([
      0, 0, 0, 0,
      0, 0, 0, 0,
      0, 0, 0, 0,
      0, 0, 0, 0,
    ], 4));
    geometry.setAttribute("skinWeight", new THREE.Float32BufferAttribute([
      1, 0, 0, 0,
      1, 0, 0, 0,
      1, 0, 0, 0,
      1, 0, 0, 0,
    ], 4));
    geometry.setIndex([0, 1, 2, 0, 2, 3]);
    const material = new THREE.MeshBasicMaterial();
    const mesh = new THREE.SkinnedMesh(geometry, material);
    mesh.name = "foot-mesh";
    root.add(mesh);
    root.updateMatrixWorld(true);
    mesh.bind(new THREE.Skeleton([foot, toe]));
    root.updateMatrixWorld(true);

    const parts = buildFootMeshParts(root, mapping("foot_l", "toe_l"));
    expect(parts.left).toHaveLength(1);
    const projection = projectFootParts(parts.left);
    expect(projection?.triangleCount).toBe(2);
    expect(projection?.minX).toBeCloseTo(-0.1);
    expect(projection?.maxX).toBeCloseTo(0.1);
    expect(projection?.minY).toBeCloseTo(-0.2);
    expect(projection?.maxY).toBeCloseTo(0.2);

    geometry.dispose();
    material.dispose();
    mesh.skeleton.dispose();
  });
});
