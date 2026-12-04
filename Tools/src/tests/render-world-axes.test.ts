import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { disposeWorldAxes, WorldAxes } from "../core/render/worldAxes";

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
