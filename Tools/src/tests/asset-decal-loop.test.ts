import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { loadAssetFiles } from "../core/assets/loader";
import { disposeObject3D } from "../core/assets/dispose";
import { mergeDemoAssets } from "../core/assets/demoAssets";
import { findDemoClip } from "../core/assets/demoClips";
import { collectBoneCatalog } from "../core/runtime/assetRuntime";
import { autoMapRig } from "../core/rig/autoMap";
import { estimateSoles } from "../core/rig/sole";
import { analyzeClip } from "../core/analysis/index";
import type { AnalyzeBoneNames } from "../core/analysis/api";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import { computeInitialContactDecals } from "../core/debug/initialContact";
import { InitialContactDecalPreview } from "../core/render/initialContactDecals";
import {
  measureGroundTravelBetween,
  measurePreviewGroundTrack,
} from "../core/generate/contactMotion";
import { inferClipRole } from "../core/animation/clipSelection";
import type { LoadedAsset } from "../types/asset";

const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2);

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function loadBundle(): Promise<LoadedAsset> {
  const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [{ asset: ual2.asset, source: "UAL2" }]);
  disposeObject3D(ual2.asset.root);
  return merged;
}

function analyzeDemo(asset: LoadedAsset, clipName: string) {
  const catalog = collectBoneCatalog(asset.root);
  const mapping = autoMapRig(catalog);
  const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
  const boneNames: AnalyzeBoneNames = {
    root: mapping.root.bone,
    hips: mapping.hips.bone,
    leftFoot: mapping.leftFoot.bone,
    rightFoot: mapping.rightFoot.bone,
    leftToe: mapping.leftToe.bone,
    rightToe: mapping.rightToe.bone,
  };
  return analyzeClip({
    root: asset.root,
    clips: asset.clips,
    clipName,
    clipRole: inferClipRole(clipName),
    clipLoop: findDemoClip(clipName)?.loop ?? null,
    boneNames,
    sole,
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    mass: 80,
    contactOffsets: { left: 0, right: 0 },
    unitScale: asset.meta.appliedUnitScale,
    sourceUpAxis: asset.meta.sourceUpAxis,
    onProgress: () => undefined,
    signal: new AbortController().signal,
  });
}

describe.skipIf(!HAS_DEMO)("loop seam contact decals on the demo bundle", () => {
  it("keeps one footprint per wrapped plant and carries it across the clip start", async () => {
    const asset = await loadBundle();
    try {
      const analysis = await analyzeDemo(asset, "Walk_Fwd_Loop");
      const marks = computeInitialContactDecals(analysis);
      const wrapped = marks.filter((mark) => mark.seamEndTime !== undefined);
      expect(wrapped.length).toBeGreaterThan(0);
      for (const mark of wrapped) {
        expect(mark.startTime).toBeGreaterThan(mark.seamEndTime ?? 0);
        expect(mark.cycleDurationS ?? 0).toBeCloseTo(analysis.metrics.durationS, 5);
      }
      // One plant per foot per cycle: the wrapped right stance is not also stamped at the clip
      // start as a second "0 ms" footprint.
      expect(marks.filter((mark) => mark.foot === "right")).toHaveLength(1);
      expect(marks.filter((mark) => mark.foot === "left")).toHaveLength(1);

      const track = measurePreviewGroundTrack(analysis);
      expect(track).not.toBeNull();
      if (track === null) return;
      const rightMark = marks.find((mark) => mark.foot === "right");
      expect(rightMark).toBeDefined();
      if (rightMark === undefined) return;

      const preview = new InitialContactDecalPreview();
      const decalGroup = (): THREE.Group => preview.group.children[0] as THREE.Group;
      const right = (): THREE.Mesh => decalGroup().getObjectByName("contact-decal-right-0") as THREE.Mesh;
      const travel = measureGroundTravelBetween(track, rightMark.startTime, 0);
      expect(travel).not.toBeNull();
      if (travel === null) return;

      // At the real tail touchdown the stamp sits at its authored footprint.
      preview.update(true, analysis, { modelHeightM: 1.8, time: rightMark.startTime });
      const baseX = right().position.x;
      const baseY = right().position.y;

      // At the loop start the same footprint is visible at the position the ground has carried it
      // to. There is no separate -seam mesh and no new 0 ms sole sample.
      preview.update(true, analysis, {
        modelHeightM: 1.8,
        time: 0,
        groundTravelBetween: (fromTime, toTime) => measureGroundTravelBetween(track, fromTime, toTime),
      });
      expect(decalGroup().getObjectByName("contact-decal-right-0-seam")).toBeUndefined();
      expect(right().visible).toBe(true);
      expect(right().position.x).toBeCloseTo(baseX + (travel[0] ?? 0), 6);
      expect(right().position.y).toBeCloseTo(baseY + (travel[1] ?? 0), 6);

      // During the swing between the continuation lift-off and the next touchdown the stamp is
      // hidden, then the real tail plant is revealed again at its own touchdown.
      preview.update(true, analysis, { modelHeightM: 1.8, time: 0.3 });
      expect(right().visible).toBe(false);
      preview.update(true, analysis, { modelHeightM: 1.8, time: rightMark.startTime });
      expect(right().visible).toBe(true);
      expect(right().position.x).toBeCloseTo(baseX, 6);
      expect(right().position.y).toBeCloseTo(baseY, 6);
      preview.dispose();
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);
});