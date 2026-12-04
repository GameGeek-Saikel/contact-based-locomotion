import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import {
  fitPivotSeries,
  measurePackedPointMotion,
  measureProbePairMotion,
  measureSoleMotionSeries,
} from "../core/analysis/rigid";
import { loadAssetFiles } from "../core/assets/loader";
import { disposeObject3D } from "../core/assets/dispose";
import { mergeDemoAssets } from "../core/assets/demoAssets";
import { collectBoneCatalog } from "../core/runtime/assetRuntime";
import { autoMapRig } from "../core/rig/autoMap";
import { estimateSoles } from "../core/rig/sole";
import { analyzeClip } from "../core/analysis/index";
import type { AnalyzeBoneNames } from "../core/analysis/api";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../types/settings";
import type { AnalysisResult } from "../types/analysis";
import { buildAutoParameters } from "../core/generate/autoParameters";
import { measurePinTravelDirection } from "../core/generate/contactBody";
import {
  buildPreviewDriveTrack,
  buildReferenceBodyTrack,
  measurePreviewSoleSlipByFoot,
  samplePreviewDrive,
} from "../core/simulation/drivePreview";
import { createBinding } from "../core/profile/defaults";
import { inferClipRole } from "../core/animation/clipSelection";
import type { LoadedAsset } from "../types/asset";

interface Point { x: number; y: number; z: number }

/** Pack one sequence of point frames into the analysis layout. */
function packedFrames(frames: readonly Point[][]): Float32Array {
  const pointCount = frames[0]?.length ?? 0;
  const data = new Float32Array(frames.length * pointCount * 3);
  frames.forEach((frame, index) => {
    frame.forEach((point, pointIndex) => {
      const base = (index * pointCount + pointIndex) * 3;
      data[base] = point.x;
      data[base + 1] = point.y;
      data[base + 2] = point.z;
    });
  });
  return data;
}

/** Four points of a flat square patch around the origin. */
function patch(half = 0.1): Point[] {
  return [
    { x: -half, y: -half, z: 0 },
    { x: half, y: -half, z: 0 },
    { x: -half, y: half, z: 0 },
    { x: half, y: half, z: 0 },
  ];
}

/** Rotate a point about the origin by one angle. */
function rotate(point: Point, angle: number): Point {
  return {
    x: point.x * Math.cos(angle) - point.y * Math.sin(angle),
    y: point.x * Math.sin(angle) + point.y * Math.cos(angle),
    z: point.z,
  };
}

describe("rotation-aware foot kinematics", () => {
  it("reads pure translation from a flat patch", () => {
    const first = patch();
    const frames = [
      first.map((point) => ({ ...point, x: point.x - 0.02 })),
      first,
      first.map((point) => ({ ...point, x: point.x + 0.02 })),
    ];
    const motion = measurePackedPointMotion(packedFrames(frames), 4, 1, 3, 1 / 60);
    expect(motion).not.toBeNull();
    expect(motion?.pivot[0] ?? 0).toBeCloseTo(1.2, 2);
    expect(motion?.pivot[1] ?? 0).toBeCloseTo(0, 5);
    expect(motion?.yawRate ?? 0).toBeCloseTo(0, 5);
  });

  it("reports no translation for a flat foot that only yaws", () => {
    const omega = 1;
    const dt = 1 / 120;
    const first = patch(0.12);
    const frames = [
      first.map((point) => rotate(point, -omega * dt)),
      first,
      first.map((point) => rotate(point, omega * dt)),
    ];
    const motion = measurePackedPointMotion(packedFrames(frames), 4, 1, 3, dt);
    expect(motion).not.toBeNull();
    expect(Math.hypot(motion?.pivot[0] ?? 0, motion?.pivot[1] ?? 0)).toBeLessThan(1e-6);
    expect(Math.abs(motion?.yawRate ?? 0)).toBeCloseTo(omega, 2);
  });

  it("reads the rolling toe, not the heel arc, when only the toe is grounded", () => {
    const omega = 2;
    const dt = 1 / 120;
    const toeSpeed = 1;
    const local: Point[] = [
      { x: 0, y: 0, z: 0 },
      { x: -0.2, y: 0, z: 0.05 },
      { x: 0, y: 0.05, z: 0 },
    ];
    const frameAt = (step: number): Point[] => {
      const angle = step * omega * dt;
      const toeX = step * toeSpeed * dt;
      return local.map((point) => {
        const rotated = rotate(point, angle);
        return { x: rotated.x + toeX, y: rotated.y, z: point.z };
      });
    };
    const frames = [frameAt(-1), frameAt(0), frameAt(1)];
    const motion = measurePackedPointMotion(packedFrames(frames), 3, 1, 3, dt);
    expect(motion).not.toBeNull();
    expect(motion?.pivot[0] ?? 0).toBeCloseTo(toeSpeed, 2);
    expect(motion?.pivot[1] ?? 0).toBeCloseTo(0, 2);
    expect(Math.abs(motion?.yawRate ?? 0)).toBeCloseTo(omega, 2);
  });

  it("uses both probes: a flat pair is pinned by its midpoint, a lifted heel by the toe", () => {
    const dt = 1 / 120;
    const omega = 1;
    const flatHeel = new Float32Array(9);
    const flatToe = new Float32Array(9);
    const rollHeel = new Float32Array(9);
    const rollToe = new Float32Array(9);
    for (let frame = 0; frame < 3; frame += 1) {
      const step = frame - 1;
      const angle = step * omega * dt;
      const base = frame * 3;
      const heelFlat = rotate({ x: -0.1, y: 0, z: 0 }, angle);
      const toeFlat = rotate({ x: 0.1, y: 0, z: 0 }, angle);
      flatHeel[base] = heelFlat.x;
      flatHeel[base + 1] = heelFlat.y;
      flatToe[base] = toeFlat.x;
      flatToe[base + 1] = toeFlat.y;
      const toeX = step * 1 * dt;
      const heelRoll = rotate({ x: -0.2, y: 0, z: 0 }, angle);
      rollHeel[base] = heelRoll.x + toeX;
      rollHeel[base + 1] = heelRoll.y;
      rollHeel[base + 2] = 0.05;
      rollToe[base] = toeX;
      rollToe[base + 1] = 0;
      rollToe[base + 2] = 0;
    }
    const flat = measureProbePairMotion(flatHeel, flatToe, 1, 3, dt);
    expect(flat).not.toBeNull();
    expect(Math.hypot(flat?.pivot[0] ?? 0, flat?.pivot[1] ?? 0)).toBeLessThan(0.01);
    expect(Math.abs(flat?.yawRate ?? 0)).toBeCloseTo(omega, 2);
    const roll = measureProbePairMotion(rollHeel, rollToe, 1, 3, dt);
    expect(roll).not.toBeNull();
    expect(roll?.pivot[0] ?? 0).toBeCloseTo(1, 2);
  });

  it("accepts a zero pivot fit for a plant that does not translate", () => {
    const sampleCount = 5;
    const series = {
      pivotVelocity: new Float32Array(sampleCount * 2),
      yawRate: new Float32Array(sampleCount),
      sampleCount,
    };
    const fit = fitPivotSeries(series, [0, 1, 2, 3, 4], 1 / 120);
    expect(fit.velocity).toEqual([0, 0]);
    expect(fit.frames).toBe(5);
  });

  it("builds a per-sample pivot series from sole points", () => {
    const dt = 1 / 60;
    const first = patch();
    const frames = [
      first.map((point) => ({ ...point, x: point.x - 0.01 })),
      first,
      first.map((point) => ({ ...point, x: point.x + 0.01 })),
    ];
    const series = measureSoleMotionSeries(packedFrames(frames), 4, 3, dt);
    expect(series).not.toBeNull();
    expect(series?.pivotVelocity[2] ?? 0).toBeCloseTo(0.6, 2);
    expect(series?.yawRate[1] ?? 1).toBeCloseTo(0, 5);
  });
});

const DEMO_ROOT = new URL("../../../Demo/Assets/", import.meta.url);
const UAL1 = fileURLToPath(new URL("UniversalAnimationLibrary/UAL1.glb", DEMO_ROOT));
const UAL2 = fileURLToPath(new URL("UniversalAnimationLibrary2/UAL2.glb", DEMO_ROOT));
const ENTRY = fileURLToPath(new URL("AiExpandedAssets/UAL_Expanded.glb", DEMO_ROOT));
const HAS_DEMO = existsSync(UAL1) && existsSync(UAL2) && existsSync(ENTRY);

function demoFile(path: string, name: string): File {
  const buffer = readFileSync(path);
  const bytes = new Uint8Array(buffer.byteLength);
  bytes.set(buffer);
  return new File([bytes], name, { lastModified: 0 });
}

async function loadDemoBundle(): Promise<LoadedAsset> {
  const primary = await loadAssetFiles({ files: [demoFile(UAL1, "UAL1.glb")], upAxis: "Y", unitScale: 1 });
  const ual2 = await loadAssetFiles({ files: [demoFile(UAL2, "UAL2.glb")], upAxis: "Y", unitScale: 1 });
  const entry = await loadAssetFiles({ files: [demoFile(ENTRY, "UAL_Expanded.glb")], upAxis: "Y", unitScale: 1 });
  if (!primary.ok || !ual2.ok || !entry.ok) throw new Error("demo import failed");
  const merged = mergeDemoAssets(primary.asset, [
    { asset: ual2.asset, source: "UAL2" },
    { asset: entry.asset, source: "Expanded" },
  ]);
  disposeObject3D(ual2.asset.root);
  disposeObject3D(entry.asset.root);
  return merged;
}

function analyzeDemo(asset: LoadedAsset, clipName: string): Promise<AnalysisResult> {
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
}

describe.skipIf(!HAS_DEMO)("turning entry regression", () => {
  it("authors each plant along its own measured direction and covers the 2D travel", async () => {
    const asset = await loadDemoBundle();
    try {
      for (const clipName of ["Jog_Fwd_L_Enter", "Jog_Fwd_R_Enter"] as const) {
        const result = await analyzeDemo(asset, clipName);
        const role = inferClipRole(clipName);
        const generated = buildAutoParameters({
          analysis: result,
          role,
          mass: 80,
          fallback: createBinding(role),
        });
        expect(result.loop.mode, clipName).toBe("once");
        expect(generated.contacts.length, clipName).toBeGreaterThan(0);
        const yawing = result.contacts.filter((contact) => Math.abs(contact.yawRad ?? 0) > 0.3);
        expect(yawing.length, clipName).toBeGreaterThan(0);
        const travelDirection = measurePinTravelDirection(result);
        expect(travelDirection, clipName).not.toBeNull();
        if (travelDirection === null) continue;
        for (const contact of generated.contacts) {
          expect(Math.hypot(contact.impulse[0], contact.impulse[1]), clipName).toBeGreaterThan(1);
        }
        const reference = buildReferenceBodyTrack(result, travelDirection);
        expect(reference, clipName).not.toBeNull();
        const track = buildPreviewDriveTrack({
          analysis: result,
          animation: {
            id: "generated",
            animId: clipName,
            role,
            contacts: generated.contacts,
            binding: generated.binding,
            note: "",
          },
          mass: 80,
          tickRateHz: 60,
          periodic: false,
        });
        expect(track, clipName).not.toBeNull();
        if (reference === null || track === null) continue;
        const target = reference.cycleDisplacement;
        const simulated = track.cycleDisplacement;
        const targetLength = Math.hypot(target[0], target[1]);
        const simulatedLength = Math.hypot(simulated[0], simulated[1]);
        expect(Math.abs(simulatedLength - targetLength) / targetLength, clipName).toBeLessThan(0.08);
        const targetAngle = Math.atan2(target[1], target[0]);
        const simulatedAngle = Math.atan2(simulated[1], simulated[0]);
        const difference = Math.abs(Math.atan2(
          Math.sin(simulatedAngle - targetAngle),
          Math.cos(simulatedAngle - targetAngle),
        ));
        expect(difference, clipName).toBeLessThan(0.45);
        const slip = measurePreviewSoleSlipByFoot(result, track);
        expect(slip.left, clipName).toBeLessThan(0.6);
        expect(slip.right, clipName).toBeLessThan(0.35);
      }
    } finally {
      disposeObject3D(asset.root);
    }
  }, 180_000);

  it("keeps the straight jog entry sole slip below the push slide", async () => {
    const asset = await loadDemoBundle();
    try {
      const clipName = "Jog_Fwd_Enter";
      const result = await analyzeDemo(asset, clipName);
      const role = inferClipRole(clipName);
      const generated = buildAutoParameters({
        analysis: result,
        role,
        mass: 80,
        fallback: createBinding(role),
      });
      const track = buildPreviewDriveTrack({
        analysis: result,
        animation: {
          id: "generated",
          animId: clipName,
          role,
          contacts: generated.contacts,
          binding: generated.binding,
          note: "",
        },
        mass: 80,
        tickRateHz: 60,
        periodic: false,
      });
      expect(track).not.toBeNull();
      if (track === null) return;
      const slip = measurePreviewSoleSlipByFoot(result, track);
      // Offset of the left foot's lowest sole point from its own touchdown stamp, which is what the
      // world-space contact decal shows.
      const decalOffset = (time: number): number[] | null => {
        const series = result.series;
        const stance = result.contacts
          .filter((contact) => contact.foot === "left")
          .sort((left, right) => left.startTime - right.startTime)[0];
        if (stance === undefined) return null;
        const points = series.feet.left.solePoints;
        if (points === undefined) return null;
        const pointCount = Math.max(1, series.feet.left.solePointCount ?? 1);
        const at = (sampleTime: number): { x: number; y: number; stampX: number; stampY: number } | null => {
          const index = Math.min(series.sampleCount - 1, Math.max(0, Math.round(sampleTime * series.sampleRate)));
          const state = samplePreviewDrive(track, sampleTime);
          if (state === null) return null;
          let lowest = 0;
          let lowestZ = Number.POSITIVE_INFINITY;
          for (let point = 0; point < pointCount; point += 1) {
            const z = points[(index * pointCount + point) * 3 + 2] ?? 0;
            if (z < lowestZ) { lowestZ = z; lowest = point; }
          }
          const x = (points[(index * pointCount + lowest) * 3] ?? 0) + state.displacement[0];
          const y = (points[(index * pointCount + lowest) * 3 + 1] ?? 0) + state.displacement[1];
          return { x, y, stampX: 0, stampY: 0 };
        };
        const startState = samplePreviewDrive(track, stance.startTime);
        const startIndex = stance.startIndex;
        let lowest = 0;
        let lowestZ = Number.POSITIVE_INFINITY;
        for (let point = 0; point < pointCount; point += 1) {
          const z = points[(startIndex * pointCount + point) * 3 + 2] ?? 0;
          if (z < lowestZ) { lowestZ = z; lowest = point; }
        }
        const stampX = (points[(startIndex * pointCount + lowest) * 3] ?? 0) + (startState?.displacement[0] ?? 0);
        const stampY = (points[(startIndex * pointCount + lowest) * 3 + 1] ?? 0) + (startState?.displacement[1] ?? 0);
        const current = at(time);
        if (current === null) return null;
        return [Number((current.x - stampX).toFixed(3)), Number((current.y - stampY).toFixed(3))];
      };
      // The left foot must not walk away from its own contact stamp during the stance; this is the
      // slide a designer sees as the footprint separating from the sole. The 0.5 s value is the
      // residual of the 3-row model under the row's friction, not a missed onset.
      const at046 = decalOffset(0.46);
      expect(at046).not.toBeNull();
      if (at046 !== null) expect(Math.hypot(at046[0], at046[1])).toBeLessThan(0.1);
      const at050 = decalOffset(0.5);
      expect(at050).not.toBeNull();
      if (at050 !== null) expect(Math.hypot(at050[0], at050[1])).toBeLessThan(0.16);
      expect(slip.left).toBeLessThan(0.4);
      expect(slip.right).toBeLessThan(0.18);
    } finally {
      disposeObject3D(asset.root);
    }
  }, 120_000);
});
