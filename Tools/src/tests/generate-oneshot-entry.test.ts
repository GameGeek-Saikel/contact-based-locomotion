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
import { buildAutoParameters } from '../core/generate/autoParameters';
import { createBinding } from '../core/profile/defaults';
import { inferClipRole } from '../core/animation/clipSelection';
import {
  buildPreviewDriveTrack,
  buildReferenceBodyTrack,
  measurePreviewSoleSlipByFoot,
} from '../core/simulation/drivePreview';
import { FEET } from '../types/common';

const ASSET = fileURLToPath(new URL('../../../Demo/Assets/AiExpandedAssets/UAL_Expanded.glb', import.meta.url));
const HAS_ASSET = existsSync(ASSET);

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function analyzeEntry(clipName: string): Promise<AnalysisResult> {
  const outcome = await loadAssetFiles({ files: [demoFile(ASSET, 'UAL_Expanded.glb')], upAxis: 'Y', unitScale: 1 });
  expect(outcome.ok).toBe(true);
  if (!outcome.ok) throw new Error('expanded entry import failed');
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
      clipLoop: false,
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

/**
 * Rotation-aware body speed the loaded feet imply at the first loaded sample, m/s.
 *
 * The reference averages the loaded feet's pivot velocities, so the entry check has to read the
 * same translation witness; the raw lower probe adds the foot's pose yaw and overstates it.
 */
function firstLoadedFootSpeed(analysis: AnalysisResult): number {
  const series = analysis.series;
  for (let index = 0; index < series.sampleCount; index += 1) {
    const speeds: number[] = [];
    for (const foot of FEET) {
      if (series.feet[foot].contact[index] !== 1) continue;
      const pivot = series.feet[foot].pivotVelocity;
      if (pivot === undefined) continue;
      const vx = pivot[index * 2] ?? 0;
      const vy = pivot[index * 2 + 1] ?? 0;
      if (Number.isFinite(vx) && Number.isFinite(vy)) speeds.push(Math.hypot(vx, vy));
    }
    if (speeds.length > 0) return speeds.reduce((sum, value) => sum + value, 0) / speeds.length;
  }
  return 0;
}

describe.skipIf(!HAS_ASSET)('one-shot entry generation', () => {
  it("replays from the animation's entry speed and keeps the sole planted", async () => {
    const result = await analyzeEntry('Jog_Fwd_Enter');
    expect(result.loop.mode).toBe('once');
    const role = inferClipRole('Jog_Fwd_Enter');
    const reference = buildReferenceBodyTrack(result);
    expect(reference).not.toBeNull();
    if (reference === null) return;
    const entrySpeed = Math.hypot(reference.velocity[0] ?? 0, reference.velocity[1] ?? 0);
    // The clip-wide push ground is 4 m/s; the first pose stands on feet that move at about
    // 0.5 m/s. The replay must start at the feet's speed, not at the later push plant's.
    const footSpeed = firstLoadedFootSpeed(result);
    expect(entrySpeed).toBeCloseTo(footSpeed, 1);
    expect(entrySpeed).toBeLessThan(1);

    const generated = buildAutoParameters({
      analysis: result,
      role,
      mass: 80,
      fallback: createBinding(role),
    });
    expect(generated.contacts.length).toBe(3);
    for (const contact of generated.contacts) {
      expect(contact.onset).toBeGreaterThanOrEqual(0);
      expect(contact.onset).toBeLessThan(generated.binding.stanceWindowS);
      expect(contact.shape.length).toBeGreaterThanOrEqual(1);
      expect(contact.shape.at(-1) ?? 0).toBeGreaterThan(0);
    }
    const track = buildPreviewDriveTrack({
      analysis: result,
      animation: {
        id: 'generated',
        animId: result.clipName,
        role,
        contacts: generated.contacts,
        binding: generated.binding,
        note: '',
      },
      mass: 80,
      tickRateHz: 60,
      periodic: false,
    });
    expect(track).not.toBeNull();
    if (track === null) return;
    expect(Math.hypot(track.initialVelocity[0], track.initialVelocity[1])).toBeCloseTo(footSpeed, 1);
    // The replay covers the measured travel; otherwise the following loop starts on the wrong
    // foot and adds a second slide.
    const referenceTravel = Math.hypot(reference.cycleDisplacement[0], reference.cycleDisplacement[1]);
    const replayTravel = Math.hypot(track.cycleDisplacement[0], track.cycleDisplacement[1]);
    expect(Math.abs(replayTravel - referenceTravel)).toBeLessThan(Math.max(0.02, referenceTravel * 0.03));
    // The sole stays near the authored path. The source clip turns 0.57 m/s into 4.0 m/s inside
    // one 0.1 s push, so the remaining distance is the source motion, not a missed onset.
    const slip = measurePreviewSoleSlipByFoot(result, track);
    expect(slip.left).toBeLessThan(0.4);
    expect(slip.right).toBeLessThan(0.15);
  }, 120_000);
});
