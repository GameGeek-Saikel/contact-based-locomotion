// Merged Studio tests: render-camera-controls, render-camera-framing, render-contact-footprint-projection, render-navigation-gizmo, render-world-axes.

import * as THREE from "three";
import { MOUSE } from "three";
import { describe, expect, it } from "vitest";
import { PREVIEW_MOUSE_BUTTONS, PREVIEW_SCREEN_SPACE_PANNING } from "../core/render/cameraControls";
import { axisViewFraming, groundExtent, perspectiveDistanceForHalfHeight, type ModelBounds } from "../core/render/cameraFraming";
import { buildFootMeshParts, projectFootParts } from "../core/render/contactFootprintProjection";
import type { RigMapping } from "../types/rig";
import { projectGizmoAxes, projectGizmoNegativeAxes } from "../core/render/navigationGizmo";
import { WorldAxes, disposeWorldAxes } from "../core/render/worldAxes";

// ---- render-camera-controls ----
{
describe("preview camera mouse mapping", () => {
  it("orbits with the left button, pans with the middle, and keeps wheel dolly", () => {
    expect(PREVIEW_MOUSE_BUTTONS.LEFT).toBe(MOUSE.ROTATE);
    expect(PREVIEW_MOUSE_BUTTONS.MIDDLE).toBe(MOUSE.PAN);
    expect(PREVIEW_MOUSE_BUTTONS.RIGHT).toBe(MOUSE.PAN);
    // Screen-space pan changes the camera's local up as well, so middle drag can change height.
    expect(PREVIEW_SCREEN_SPACE_PANNING).toBe(true);
  });
});
}

// ---- render-camera-framing ----
{
const BOUNDS: ModelBounds = {
  min: [-0.3, -0.2, 0],
  max: [0.3, 0.2, 1.8],
  size: [0.6, 0.4, 1.8],
  center: [0, 0, 0.9],
};

describe("Z-up camera framing", () => {
  it("puts the front camera on +X and keeps the target at the bounds centre", () => {
    const framing = axisViewFraming(BOUNDS, "front", 1.6);
    expect(framing.position[0]).toBeGreaterThan(0);
    expect(framing.position[1]).toBeCloseTo(0);
    expect(framing.target).toEqual([0, 0, 0.9]);
    expect(framing.up).toEqual([0, 0, 1]);
    expect(framing.halfHeight).toBeGreaterThan(0.9);
  });

  it("puts the left camera on -Y and the top camera above +Z", () => {
    const left = axisViewFraming(BOUNDS, "left", 1.6);
    expect(left.position[1]).toBeLessThan(0);
    const top = axisViewFraming(BOUNDS, "top", 1.6);
    expect(top.position[2]).toBeGreaterThan(1.8);
    expect(top.up).toEqual([0, 0, 1]);
  });

  it("grows the orthographic height for a narrow viewport", () => {
    const wideBounds: ModelBounds = { ...BOUNDS, size: [0.6, 3, 1.8] };
    const wide = axisViewFraming(wideBounds, "front", 2);
    const narrow = axisViewFraming(wideBounds, "front", 0.5);
    expect(narrow.halfHeight).toBeGreaterThan(wide.halfHeight);
  });

  it("keeps front and left at the same scale", () => {
    const front = axisViewFraming(BOUNDS, "front", 0.4);
    const left = axisViewFraming(BOUNDS, "left", 0.4);
    expect(front.halfHeight).toBeCloseTo(left.halfHeight, 10);
  });

  it("maps an orthographic half-height to the matching perspective distance", () => {
    const distance = perspectiveDistanceForHalfHeight(1, 50);
    expect(distance).toBeCloseTo(1 / Math.tan((25 * Math.PI) / 180), 6);
    expect(perspectiveDistanceForHalfHeight(2, 50)).toBeGreaterThan(distance);
    expect(perspectiveDistanceForHalfHeight(0, 50)).toBeGreaterThan(0);
  });

  it("measures the ground from the XY footprint", () => {
    expect(groundExtent(BOUNDS)).toBe(12);
    expect(groundExtent({ ...BOUNDS, size: [10, 4, 2] })).toBe(60);
  });
});
}

// ---- render-contact-footprint-projection ----
{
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
}

// ---- render-navigation-gizmo ----
{
describe("navigation gizmo projection", () => {
  it("places +X right, +Y up, and +Z at the centre when the camera looks down -Z", () => {
    const [x, y, z] = projectGizmoAxes(new THREE.Quaternion());
    expect(x?.screenX).toBeGreaterThan(52);
    expect(x?.screenY).toBeCloseTo(52);
    expect(y?.screenX).toBeCloseTo(52);
    expect(y?.screenY).toBeLessThan(52);
    expect(z?.screenX).toBeCloseTo(52);
    expect(z?.screenY).toBeCloseTo(52);
    expect(z?.depth).toBeCloseTo(1);
  });

  it("places the negative axes on the opposite side and behind the centre", () => {
    const [x, y, z] = projectGizmoNegativeAxes(new THREE.Quaternion());
    expect(x?.screenX).toBeLessThan(52);
    expect(x?.screenY).toBeCloseTo(52);
    expect(y?.screenX).toBeCloseTo(52);
    expect(y?.screenY).toBeGreaterThan(52);
    expect(z?.screenX).toBeCloseTo(52);
    expect(z?.screenY).toBeCloseTo(52);
    expect(z?.depth).toBeCloseTo(-1);
    expect(z?.radius).toBeGreaterThan(0);
  });

  it("keeps the studio axis colors and labels", () => {
    const projections = projectGizmoAxes(new THREE.Quaternion());
    expect(projections.map((entry) => entry.label)).toEqual(["X", "Y", "Z"]);
    expect(projections.map((entry) => entry.color)).toEqual(["#ff6b6b", "#74e6a8", "#6fa8ff"]);
    expect(projectGizmoNegativeAxes(new THREE.Quaternion()).map((entry) => entry.color)).toEqual([
      "#ff6b6b",
      "#74e6a8",
      "#6fa8ff",
    ]);
  });

  it("ends each shaft at the projected ball edge instead of overshooting it", () => {
    const rotated = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.5, 0.7, 0));
    for (const projection of projectGizmoAxes(rotated)) {
      const ballDistance = Math.hypot(projection.screenX - 52, projection.screenY - 52);
      const lineDistance = Math.hypot(projection.lineX - 52, projection.lineY - 52);
      expect(lineDistance).toBeLessThan(ballDistance);
      expect(lineDistance).toBeGreaterThanOrEqual(0);
    }
  });

  it("moves the ball toward the viewer and scales it up on the +Z axis", () => {
    const before = projectGizmoAxes(new THREE.Quaternion()).find((entry) => entry.axis === "z");
    const rotated = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
    const after = projectGizmoAxes(rotated).find((entry) => entry.axis === "z");
    expect(before?.scale).not.toBeCloseTo(after?.scale ?? 0, 3);
  });
});
}

// ---- render-world-axes ----
{
describe("world axes", () => {
  it("draws a shaft and a flat arrowhead for every axis", () => {
    const group = new WorldAxes(1);
    expect(group.name).toBe("world-axes");
    expect(group.children).toHaveLength(6);
    for (const name of ["x", "y", "z"]) {
      expect(group.getObjectByName("world-axis-" + name)).toBeInstanceOf(THREE.Line);
      const head = group.getObjectByName("world-axis-" + name + "-head");
      expect(head).toBeInstanceOf(THREE.Mesh);
      const material = (head as THREE.Mesh).material as THREE.MeshBasicMaterial;
      expect(material.side).toBe(THREE.DoubleSide);
      expect((head as THREE.Mesh).geometry.getAttribute("position").count).toBe(3);
    }
    disposeWorldAxes(group);
  });

  it("places each arrowhead at the end of its axis", () => {
    const size = 2;
    const group = new WorldAxes(size);
    const readTip = (name: string): THREE.Vector3 => {
      const head = group.getObjectByName(name + "-head") as THREE.Mesh;
      return new THREE.Vector3().fromBufferAttribute(head.geometry.getAttribute("position"), 0);
    };
    expect(readTip("world-axis-x").x).toBeCloseTo(size);
    expect(readTip("world-axis-y").y).toBeCloseTo(size);
    expect(readTip("world-axis-z").z).toBeCloseTo(size);
    disposeWorldAxes(group);
  });

  it("keeps the horizontal X and Y arrowheads in the ground plane", () => {
    const group = new WorldAxes(1);
    for (const name of ["x", "y"]) {
      const head = group.getObjectByName("world-axis-" + name + "-head") as THREE.Mesh;
      const positions = head.geometry.getAttribute("position");
      for (let index = 0; index < positions.count; index += 1) {
        expect(positions.getZ(index)).toBeCloseTo(0);
      }
    }
    disposeWorldAxes(group);
  });

  it("yaws the vertical arrowhead toward the camera", () => {
    const group = new WorldAxes(1);
    const camera = new THREE.PerspectiveCamera();
    camera.position.set(5, 0, 0);
    group.faceCamera(camera);
    const zHead = group.getObjectByName("world-axis-z-head") as THREE.Mesh;
    expect(zHead.rotation.z).toBeCloseTo(-Math.PI / 2);
    disposeWorldAxes(group);
  });

  it("depth-tests every material so the character occludes the triad", () => {
    const group = new WorldAxes(1);
    group.traverse((object) => {
      if (object instanceof THREE.Mesh === false && object instanceof THREE.Line === false) return;
      const material = object.material as THREE.Material;
      expect(material.depthTest).toBe(true);
      expect(material.depthWrite).toBe(object instanceof THREE.Mesh);
    });
    disposeWorldAxes(group);
  });
});
}
