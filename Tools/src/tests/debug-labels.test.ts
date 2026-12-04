import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { projectDebugLabels } from "../core/render/debugLabels";
import { DEBUG_PREVIEW_KEYS, createDefaultDebugPreviews } from "../types/debug";

describe("debug labels", () => {
  it("projects a world point to the center of a centered camera", () => {
    const camera = new THREE.PerspectiveCamera(50, 1, 0.1, 100);
    camera.position.set(0, 0, 5);
    camera.lookAt(0, 0, 0);
    camera.updateMatrixWorld();
    const labels = projectDebugLabels(
      [{ id: "center", text: "1.00 m/s", world: [0, 0, 0], color: "#fff", offsetPx: [10, -10] }],
      camera,
      800,
      600,
    );
    expect(labels[0]?.x).toBeCloseTo(410);
    expect(labels[0]?.y).toBeCloseTo(290);
    expect(labels[0]?.visible).toBe(true);
  });

  it("hides a point behind the camera", () => {
    const camera = new THREE.PerspectiveCamera(50, 1, 0.1, 100);
    camera.position.set(0, 0, 5);
    camera.lookAt(0, 0, 0);
    camera.updateMatrixWorld();
    const labels = projectDebugLabels(
      [{ id: "behind", text: "x", world: [0, 0, 10], color: "#fff" }],
      camera,
      800,
      600,
    );
    expect(labels[0]?.visible).toBe(false);
  });

  it("registers the seven preview layers with independent defaults", () => {
    expect(DEBUG_PREVIEW_KEYS).toHaveLength(7);
    const defaults = createDefaultDebugPreviews();
    expect(defaults.initialContactDecal).toBe(true);
    expect(defaults.slipTrajectory).toBe(false);
    expect(defaults.bodyVelocity).toBe(false);
  });
});