import { existsSync, readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { loadAssetFiles } from '../core/assets/loader';
import { disposeObject3D } from '../core/assets/dispose';
import { collectBoneCatalog } from '../core/runtime/assetRuntime';
import { autoMapRig } from '../core/rig/autoMap';
import { estimateSoles } from '../core/rig/sole';
import { analyzeClip } from '../core/analysis/index';
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from '../types/settings';
import type { AnalyzeBoneNames } from '../core/analysis/api';
import type { AnalysisResult } from '../types/analysis';
import type { Foot } from '../types/common';

const ASSET = fileURLToPath(new URL('../../../Demo/Assets/AiExpandedAssets/UAL_Expanded.glb', import.meta.url));
const RM_ASSET = fileURLToPath(new URL('../../../Demo/Assets/AiExpandedAssets/UAL_Expanded_RM.glb', import.meta.url));
const LOOP_ASSET = fileURLToPath(new URL('../../../Demo/Assets/UniversalAnimationLibrary/UAL1.glb', import.meta.url));
const HAS_ASSET = existsSync(ASSET) && existsSync(RM_ASSET) && existsSync(LOOP_ASSET);
const CLIPS = [
  ['Jog_Fwd_Enter', 'Jog_Fwd_Loop', 0.5333],
  ['Jog_Fwd_L_Enter', 'Jog_Fwd_L_Loop', 0.5333],
  ['Jog_Fwd_R_Enter', 'Jog_Fwd_R_Loop', 0.5333],
] as const;

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function analyze(path: string, file: string, clipName: string, loop: boolean): Promise<AnalysisResult> {
  const outcome = await loadAssetFiles({ files: [demoFile(path, file)], upAxis: 'Y', unitScale: 1 });
  expect(outcome.ok).toBe(true);
  if (!outcome.ok) throw new Error('import failed');
  const asset = outcome.asset;
  try {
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
    return await analyzeClip({
      root: asset.root,
      clips: asset.clips,
      clipName,
      clipRole: 'run',
      clipLoop: loop,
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
  } finally {
    disposeObject3D(asset.root);
  }
}

function heightAt(result: AnalysisResult, foot: Foot, time: number): number {
  const times = result.series.times;
  const heights = result.series.feet[foot].height;
  let best = 0;
  let bestDistance = Number.POSITIVE_INFINITY;
  for (let index = 0; index < times.length; index += 1) {
    const distance = Math.abs((times[index] ?? 0) - time);
    if (distance < bestDistance) { bestDistance = distance; best = index; }
  }
  return heights[best] ?? 0;
}

describe.skipIf(!HAS_ASSET)('expanded jog entry asset', () => {
  it('ends the push on the loop ground speed and keeps both stances planted', async () => {
    for (const [clip, loopClip, leftEnd] of CLIPS) {
      const result = await analyze(ASSET, 'UAL_Expanded.glb', clip, false);
      const loop = await analyze(LOOP_ASSET, 'UAL1.glb', loopClip, true);
      expect(result.loop.mode, clip).toBe('once');
      expect(result.loop.features.poseRangeRatio ?? 0, clip).toBeGreaterThan(0.15);

      // Three contacts stay: the long left support, the right first step, and the right
      // push. The left lifts two timeline frames early because the leg is straight at 0.55;
      // the right push keeps its authored 0.533-0.633 window.
      expect(result.contacts.length, clip).toBe(3);
      const left = result.contacts.find((contact) => contact.foot === 'left');
      const right = result.contacts.filter((contact) => contact.foot === 'right');
      expect(left, clip).toBeDefined();
      expect(right.length, clip).toBe(2);
      expect(left?.endTime ?? 0, clip).toBeCloseTo(leftEnd, 2);
      expect(right[1]?.endTime ?? 0, clip).toBeCloseTo(0.633, 2);

      // The ball stays pinned through the support and the push; only foot roll remains.
      expect(left?.stable, clip).toBe(true);
      expect(right[1]?.stable, clip).toBe(true);
      // A rolling heel leaves a few centimetres of sole-point residual; the pinned point
      // itself stays put. 40 mm keeps the bound meaningful without failing on foot roll.
      expect(left?.slipDistanceM ?? 1, clip).toBeLessThan(0.04);
      expect(right[1]?.slipDistanceM ?? 1, clip).toBeLessThan(0.04);

      // The push hands the loop its own ground speed. The in-place clip cannot show that
      // directly at a lift-off sample, so the root-motion variant proves it: the root leaves
      // the clip on the loop's measured floor and the planted feet do not drift in world space.
      const loopGround = loop.groundVelocity;
      expect(loopGround, clip).not.toBeNull();
      const loopSpeed = Math.hypot(loopGround?.[0] ?? 0, loopGround?.[1] ?? 0);
      const rm = await analyze(RM_ASSET, 'UAL_Expanded_RM.glb', clip, false);
      expect(rm.rootMotionDetected, clip).toBe('root-motion');
      const last = rm.series.sampleCount - 1;
      // The studio world is Z-up, so the ground plane is X/Y.
      const endSpeed = Math.hypot(
        rm.series.rootVelocity[last * 3] ?? 0,
        rm.series.rootVelocity[last * 3 + 1] ?? 0,
      );
      expect(endSpeed, clip).toBeCloseTo(loopSpeed, 0);
      expect(rm.metrics.foot.maxSlipDistanceM ?? 1, clip).toBeLessThan(0.03);

      // The leg never has to stretch: the left support ends inside its reach.
      expect(heightAt(result, 'left', 0.45), clip).toBeLessThan(0.008);
      expect(heightAt(result, 'right', 0.57), clip).toBeLessThan(0.008);
      expect(result.metrics.foot.minClearanceM ?? 0, clip).toBeGreaterThan(0);
      const warnings = result.warnings.map((warning) => warning.code);
      expect(warnings, clip).not.toContain('foot-penetration');
      expect(warnings, clip).not.toContain('contact-slip');
    }
  }, 180_000);

  it('starts on Idle and ends on the matching loop flight pose', async () => {
    for (const [clip] of CLIPS) {
      const result = await analyze(ASSET, 'UAL_Expanded.glb', clip, false);
      const first = 0;
      const last = result.series.sampleCount - 1;
      const heightAtSample = (foot: Foot, index: number): number => result.series.feet[foot].height[index] ?? 0;
      expect(heightAtSample('left', first), clip).toBeLessThan(0.003);
      expect(heightAtSample('right', first), clip).toBeLessThan(0.003);
      expect(heightAtSample('left', last), clip).toBeGreaterThan(0.04);
      expect(heightAtSample('right', last), clip).toBeGreaterThan(0.2);
      expect(result.series.times[last] ?? 0, clip).toBeCloseTo(0.9, 3);
    }
  }, 120_000);
});