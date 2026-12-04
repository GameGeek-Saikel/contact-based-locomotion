import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { playbackController } from "../core/animation/playbackController";

function buildAsset(): { root: THREE.Object3D; clips: THREE.AnimationClip[] } {
  const root = new THREE.Group();
  root.name = "root";
  const hip = new THREE.Object3D();
  hip.name = "hips";
  root.add(hip);
  const clip = new THREE.AnimationClip("move", 1, [
    new THREE.VectorKeyframeTrack("hips.position", [0, 1], [0, 0, 0, 1, 0, 0]),
  ]);
  const still = new THREE.AnimationClip("still", 1, [
    new THREE.VectorKeyframeTrack("hips.position", [0, 1], [0, 0, 0.5, 0, 0, 0.5]),
  ]);
  return { root, clips: [clip, still] };
}

describe("playback controller", () => {
  it("plays the bound clip and advances the pose with time", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    expect(playbackController.setClip("move")).toBe(true);
    playbackController.seek(0.5);
    playbackController.update(0);
    const hips = asset.root.getObjectByName("hips");
    expect(hips?.position.x ?? -1).toBeCloseTo(0.5, 4);
    playbackController.detachAsset();
  });

  it("advances only while playing and loops inside the duration", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    playbackController.setClip("move");
    playbackController.pause();
    playbackController.seek(0.2);
    playbackController.update(0.2);
    expect(playbackController.getTime()).toBeCloseTo(0.2, 4);
    playbackController.play();
    playbackController.update(0.3);
    expect(playbackController.getTime()).toBeCloseTo(0.5, 4);
    playbackController.update(0.8);
    expect(playbackController.getTime()).toBeLessThan(1);
    expect(playbackController.getTime()).toBeGreaterThanOrEqual(0);
    playbackController.detachAsset();
  });

  it("stops at the end in once mode and keeps the last pose", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    playbackController.configure({ loopMode: "once", speed: 1, direction: 1, rootMotionMode: "auto", rootMotionScale: 1, pelvisOffsetM: 0 });
    playbackController.setClip("move");
    playbackController.play();
    playbackController.update(2);
    expect(playbackController.getTime()).toBeCloseTo(1, 4);
    expect(playbackController.isPlaying()).toBe(false);
    playbackController.detachAsset();
  });

  it("keeps the authored end pose when seeking to a once endpoint", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    playbackController.configure({ loopMode: "once", speed: 1, direction: 1, rootMotionMode: "auto", rootMotionScale: 1, pelvisOffsetM: 0 });
    playbackController.setClip("move");
    playbackController.seek(1);
    playbackController.update(0);
    const hips = asset.root.getObjectByName("hips");
    expect(hips?.position.x ?? -1).toBeCloseTo(1, 3);
    playbackController.detachAsset();
  });

  it("reverses with the direction flag and stops at zero in once mode", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, null);
    playbackController.configure({ loopMode: "once", direction: -1 });
    playbackController.setClip("move");
    playbackController.seek(0.4);
    playbackController.play();
    playbackController.update(0.1);
    expect(playbackController.getTime()).toBeCloseTo(0.3, 4);
    playbackController.update(1);
    expect(playbackController.getTime()).toBeCloseTo(0, 4);
    expect(playbackController.isPlaying()).toBe(false);
    playbackController.detachAsset();
  });

  it("applies the pelvis offset on the studio +Z axis", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, "hips");
    playbackController.setClip("still");
    playbackController.configure({ rootMotionMode: "in-place", pelvisOffsetM: 0.2 });
    playbackController.seek(0.5);
    playbackController.update(0);
    expect(playbackController.holder.position.z).toBeCloseTo(0.2, 6);
    playbackController.detachAsset();
  });

  it("classifies a translating root as root motion and holds in place when asked", () => {
    const asset = buildAsset();
    playbackController.attach(asset.root, asset.clips, "hips");
    playbackController.setClip("move");
    expect(playbackController.getAuthoredDisplacement()).toBeGreaterThan(0.5);
    playbackController.configure({ rootMotionMode: "auto" });
    expect(playbackController.getResolvedRootMotion()).toBe("root-motion");
    playbackController.configure({ rootMotionMode: "in-place" });
    playbackController.seek(0.5);
    playbackController.update(0);
    expect(playbackController.getResolvedRootMotion()).toBe("in-place");
    playbackController.detachAsset();
  });
});