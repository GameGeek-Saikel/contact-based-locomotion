import { readFileSync } from "node:fs";
import path from "node:path";
import { describe, expect, it } from "vitest";
import { loadAssetFiles } from "../core/assets/loader";
import { disposeObject3D } from "../core/assets/dispose";

/**
 * Manual probe for a real locomotive asset that must not be committed to the repository.
 * Set LOCOMOTION_PROBE_ASSET to an absolute file path and run this file explicitly:
 *
 *   $env:LOCOMOTION_PROBE_ASSET = "<local asset path>"
 *   npx vitest run src/tests/asset-ual-probe.test.ts
 *
 * The probe stays skipped in the normal test run because the repository does not ship that
 * asset, and source code must never point at a path outside the tool directory.
 */
const probePath = process.env.LOCOMOTION_PROBE_ASSET;
const probe = probePath === undefined ? describe.skip : describe;

probe("real asset probe", () => {
  it("imports the probe asset through the production loader", async () => {
    const filePath = probePath as string;
    const bytes = new Uint8Array(readFileSync(filePath));
    const file = new File([bytes], path.basename(filePath), { lastModified: 0 });
    const startedAt = performance.now();
    const outcome = await loadAssetFiles({ files: [file], upAxis: "Y", unitScale: 1 });
    const elapsedMs = Math.round(performance.now() - startedAt);
    if (!outcome.ok) throw new Error("probe import failed: " + JSON.stringify(outcome.error));
    const { meta, bounds } = outcome.asset;
    const summary = {
      file: path.basename(filePath),
      sizeBytes: file.size,
      importMs: elapsedMs,
      format: meta.format,
      boneCount: meta.boneCount,
      clipCount: meta.clips.length,
      meshCount: meta.meshCount,
      vertexCount: meta.vertexCount,
      materialCount: meta.materialCount,
      sourceUpAxis: meta.sourceUpAxis,
      detectedUnitScale: meta.detectedUnitScale,
      appliedUnitScale: meta.appliedUnitScale,
      rootNodeName: meta.rootNodeName,
      boundsSize: bounds.size,
      boundsMin: bounds.min,
      firstClips: meta.clips.slice(0, 5),
      fingerprint: meta.fingerprint.slice(0, 24) + "…",
    };
    console.info("asset probe: " + JSON.stringify(summary, null, 2));
    expect(meta.boneCount).toBeGreaterThan(0);
    expect(meta.clips.length).toBeGreaterThan(0);
    expect(meta.fingerprint.startsWith("sha256:")).toBe(true);
    expect(meta.appliedUnitScale).toBeGreaterThan(0);
    expect(bounds.size[2]).toBeGreaterThan(0.5);
    expect(bounds.size[2]).toBeLessThan(3);
    disposeObject3D(outcome.asset.root);
  });
});