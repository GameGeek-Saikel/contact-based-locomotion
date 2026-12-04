import { describe, expect, it } from "vitest";
import { loadAssetFiles } from "../core/assets/loader";

/** Minimal glTF document that references one external buffer. */
function externalGltf(): string {
  return JSON.stringify({
    asset: { version: "2.0" },
    scene: 0,
    scenes: [{ nodes: [] }],
    buffers: [{ uri: "mesh.bin", byteLength: 4 }],
  });
}

describe("external glTF dependency preflight", () => {
  it("lists the missing buffer and stays retryable", async () => {
    const outcome = await loadAssetFiles({
      files: [new File([externalGltf()], "external.gltf", { type: "model/gltf+json" })],
      upAxis: "Y",
      unitScale: 1,
    });
    expect(outcome.ok).toBe(false);
    if (outcome.ok) return;
    expect(outcome.error.code).toBe("missing-dependencies");
    expect(outcome.error.retryable).toBe(true);
    expect((outcome.error.missing ?? []).map((entry) => entry.name)).toEqual(["mesh.bin"]);
    expect((outcome.error.missing ?? [])[0]?.kind).toBe("buffer");
    expect(outcome.previousAssetKept).toBe(true);
  });
});
