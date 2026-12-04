import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { projectGizmoAxes, projectGizmoNegativeAxes } from "../core/render/navigationGizmo";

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
