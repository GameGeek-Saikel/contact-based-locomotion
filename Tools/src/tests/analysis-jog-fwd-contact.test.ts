import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import { loadAssetFiles } from "../core/assets/loader";
import { disposeObject3D } from "../core/assets/dispose";
import { mergeDemoAssets } from "../core/assets/demoAssets";
import { collectBoneCatalog } from "../core/runtime/assetRuntime";
import { autoMapRig } from "../core/rig/autoMap";
import { estimateSoles } from "../core/rig/sole";
import { analyzeClip } from "../core/analysis/index";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import { inferClipRole } from "../core/animation/clipSelection";
import type { LoadedAsset } from "../types/asset";
import type { AnalysisResult } from "../types/analysis";

const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2);
const describeDemo = HAS_DEMO ? describe : describe.skip;

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function loadDemoBundle(): Promise<LoadedAsset> {
  const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [{ asset: ual2.asset, source: "UAL2" }]);
  disposeObject3D(ual2.asset.root);
  return merged;
}

function analyzeDemo(asset: LoadedAsset, clipName: string): Promise<AnalysisResult> {
  const catalog = collectBoneCatalog(asset.root);
  const mapping = autoMapRig(catalog);
  const sole = estimateSoles({ bones: catalog, mapping, unitScale: asset.meta.appliedUnitScale, sampleCount: 8 });
  return analyzeClip({
    root: asset.root,
    clips: asset.clips,
    clipName,
    clipRole: inferClipRole(clipName),
    clipLoop: true,
    boneNames: {
      root: mapping.root.bone,
      hips: mapping.hips.bone,
      leftFoot: mapping.leftFoot.bone,
      rightFoot: mapping.rightFoot.bone,
      leftToe: mapping.leftToe.bone,
      rightToe: mapping.rightToe.bone,
    },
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

/** Contact ranges in 30 fps source frames, in clip order. */
function contactFrames(result: AnalysisResult): Record<"left" | "right", Array<[number, number]>> {
  const frames = (contact: { startTime: number; endTime: number }): [number, number] => [
    Math.round(contact.startTime * 30),
    Math.round(contact.endTime * 30),
  ];
  return {
    left: result.contacts.filter((contact) => contact.foot === "left").map(frames),
    right: result.contacts.filter((contact) => contact.foot === "right").map(frames),
  };
}

describeDemo("Jog_Fwd contact window", () => {
  it("keeps both calibrated plants at three source frames", async () => {
    const asset = await loadDemoBundle();
    try {
      const result = await analyzeDemo(asset, "Jog_Fwd_Loop");
      const frames = contactFrames(result);
      // The probe hovers 5.3 mm above the floor on frame 2, but the plant starts on frame 3.
      // Retaining the hover frame made each plant four frames long and left the foot sliding
      // through a frame that was never support.
      expect(frames).toEqual({ left: [[3, 5]], right: [[17, 19]] });
      for (const [start, end] of [...frames.left, ...frames.right]) {
        expect(end - start + 1).toBe(3);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});
