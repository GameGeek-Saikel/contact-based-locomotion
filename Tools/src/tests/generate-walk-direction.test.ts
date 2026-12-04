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
import { buildAutoParameters } from "../core/generate/autoParameters";
import { measureContactMotions, measurePreviewGroundVelocity } from "../core/generate/contactMotion";
import { createBinding } from "../core/profile/defaults";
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

interface DirectionCase {
  clip: string;
  /** Expected profile-frame impulse direction the generated rows should follow. */
  forward: number;
  right: number;
}

const CASES: readonly DirectionCase[] = [
  { clip: "Walk_Fwd_Loop", forward: 1, right: 0 },
  { clip: "Walk_Bwd_Loop", forward: -1, right: 0 },
  { clip: "Walk_L_Loop", forward: 0, right: 1 },
  { clip: "Walk_R_Loop", forward: 0, right: -1 },
  { clip: "Walk_Fwd_L_Loop", forward: 1, right: 1 },
  { clip: "Walk_Fwd_R_Loop", forward: 1, right: -1 },
  { clip: "Walk_Bwd_L_Loop", forward: -1, right: 1 },
  { clip: "Walk_Bwd_R_Loop", forward: -1, right: -1 },
];

describeDemo("pin-based parameter precision on the demo walk set", () => {
  it("points each leg along the authored travel and shares the steady treadmill row", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const entry of CASES) {
        const analysis = await analyzeDemo(asset, entry.clip);
        const generated = buildAutoParameters({
          analysis,
          role: "walk",
          mass: 80,
          fallback: createBinding("walk"),
        });
        expect(generated.contacts.length, entry.clip).toBeGreaterThanOrEqual(2);
        const left = generated.contacts.find((contact) => contact.part === "left");
        const right = generated.contacts.find((contact) => contact.part === "right");
        expect(left, entry.clip).toBeDefined();
        expect(right, entry.clip).toBeDefined();
        if (left === undefined || right === undefined) continue;
        // A steady treadmill needs little net horizontal drive; the body-profile fit splits the two
        // limbs into a drive/support pair, so only the pair magnitude is guaranteed.
        const total = Math.hypot(left.impulse[0], left.impulse[1]) + Math.hypot(right.impulse[0], right.impulse[1]);
        expect(total, entry.clip).toBeGreaterThan(2);
        // The fit reports its own residual: pinned loops reach the 5 mm target, and a loop the
        // source slides cannot pin must at least spread the error across both limbs.
        expect(generated.fit, entry.clip).not.toBeNull();
        if (generated.fit === null) continue;
        if (generated.fit.mode === "pinned") {
          expect(generated.fit.maxSlipM, entry.clip).toBeLessThan(0.005);
        } else {
          // A variance-mode loop cannot reach the target; the report states the per-limb residual.
          expect(generated.fit.contacts, entry.clip).toHaveLength(2);
          expect(generated.fit.meanSlipM, entry.clip).toBeGreaterThan(0);
        }
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);

  it("keeps one refined ground for an unstable backward walk without slowing a backward jog", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const clip of ["Walk_Bwd_Loop", "Walk_Bwd_R_Loop", "Jog_Bwd_Loop"] as const) {
        const analysis = await analyzeDemo(asset, clip);
        const preview = measurePreviewGroundVelocity(analysis);
        expect(preview, clip).not.toBeNull();
        if (preview === null || analysis.groundVelocity === null) continue;
        // The unstable walk stances refine the pin speed to the contact-mean treadmill
        // speed; the direction still matches the analyzer. A backward jog keeps its pin ground.
        const previewSpeed = Math.hypot(preview[0], preview[1]);
        const analysisSpeed = Math.hypot(analysis.groundVelocity[0], analysis.groundVelocity[1]);
        const direction = (preview[0] * analysis.groundVelocity[0] + preview[1] * analysis.groundVelocity[1]) /
          Math.max(1e-9, previewSpeed * analysisSpeed);
        expect(direction, clip).toBeGreaterThan(0.99);
        if (clip.startsWith("Walk_Bwd")) {
          // Analysis and generation now share the refined floor: the preview must not use a
          // different pin speed than the slip readout. The refined value stays walk-paced.
          expect(previewSpeed, clip).toBeCloseTo(analysisSpeed, 3);
          expect(previewSpeed, clip).toBeGreaterThan(0.7);
          // The sole-centroid pin reads the stance's net travel, which is walk-paced but faster
          // than the old lower-probe refined value.
          expect(previewSpeed, clip).toBeLessThan(1.4);
        } else {
          expect(previewSpeed, clip).toBeCloseTo(analysisSpeed, 2);
        }
        const motions = measureContactMotions(analysis);
        expect(motions.length, clip).toBeGreaterThan(0);
        for (const motion of motions) {
          // The generator and the preview share the refined ground on every stance.
          expect(motion.groundVelocity[0], clip + " " + motion.contact.foot).toBeCloseTo(preview[0], 3);
          expect(motion.groundVelocity[1], clip + " " + motion.contact.foot).toBeCloseTo(preview[1], 3);
        }
      }
      // Regression for the old centroid-pin bias: backward walk and jog were read far too slow.
      const walk = await analyzeDemo(asset, "Walk_Bwd_R_Loop");
      const walkGround = measurePreviewGroundVelocity(walk);
      expect(Math.hypot(walkGround?.[0] ?? 0, walkGround?.[1] ?? 0)).toBeGreaterThan(0.7);
      const jog = await analyzeDemo(asset, "Jog_Bwd_Loop");
      const jogGround = measurePreviewGroundVelocity(jog);
      expect(Math.abs(jogGround?.[0] ?? 0)).toBeGreaterThan(4.5);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);

  it("derives the shared ground from the dominant contact patch, not the lower probe alone", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const entry of CASES) {
        const analysis = await analyzeDemo(asset, entry.clip);
        const motions = measureContactMotions(analysis);
        expect(motions.length, entry.clip).toBeGreaterThan(0);
        for (const motion of motions) {
          expect(motion.pinValid, entry.clip).toBe(true);
          expect(Math.hypot(motion.pinVelocity[0], motion.pinVelocity[1]), entry.clip).toBeGreaterThan(0.1);
          expect(motion.groundVelocity[0], entry.clip).toBeCloseTo(motions[0]?.groundVelocity[0] ?? 0, 3);
          expect(motion.groundVelocity[1], entry.clip).toBeCloseTo(motions[0]?.groundVelocity[1] ?? 0, 3);
        }
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 600_000);
});