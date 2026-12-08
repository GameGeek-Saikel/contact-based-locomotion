// Merged Studio tests: session-archive, state-store.

import { beforeEach, describe, expect, it } from "vitest";
import { archiveFileName, archiveUntitledName, defaultArchiveName, listArchives, normalizeArchiveName, preferredArchiveName, purgeStaleArchives, readArchive, uniqueArchiveName } from "../core/session/archive";
import { DEMO_BUNDLE_NAME } from "../core/assets/demoClips";
import type { ArchiveSummary } from "../core/session/archive";
import { buildCurrentSnapshot, useStudioStore } from "../state/studioStore";
import { buildSessionDocument, parseSessionDocument } from "../core/session/service";
import { evaluateLoadChecks } from "../core/profile/checks";
import type { AssetMeta } from "../types/asset";

// ---- session-archive ----
{
class MemoryStorage implements Storage {
  private readonly values = new Map<string, string>();

  get length(): number {
    return this.values.size;
  }

  clear(): void {
    this.values.clear();
  }

  getItem(key: string): string | null {
    return this.values.get(key) ?? null;
  }

  key(index: number): string | null {
    return [...this.values.keys()][index] ?? null;
  }

  removeItem(key: string): void {
    this.values.delete(key);
  }

  setItem(key: string, value: string): void {
    this.values.set(key, value);
  }
}

const storage = new MemoryStorage();
(globalThis as unknown as { window: { localStorage: Storage } }).window = { localStorage: storage };

function reset(): void {
  storage.clear();
  useStudioStore.setState(useStudioStore.getInitialState(), true);
}

function summary(name: string): ArchiveSummary {
  return {
    id: "archive-test",
    name,
    createdAt: "2026-01-01T00:00:00.000Z",
    updatedAt: "2026-01-01T00:00:00.000Z",
    assetName: null,
    assetFingerprint: null,
  };
}

describe("archive names", () => {
  it("normalizes a display name without the JSON suffix", () => {
    expect(normalizeArchiveName("  my/save  ")).toBe("my-save");
    expect(normalizeArchiveName("walk.json")).toBe("walk");
    expect(normalizeArchiveName("")).toBe(archiveUntitledName());
    expect(archiveFileName("Demo")).toBe("Demo.json");
  });

  it("derives a default name from the asset", () => {
    expect(defaultArchiveName("UAL1.glb")).toBe("UAL1");
    expect(defaultArchiveName(DEMO_BUNDLE_NAME)).toBe("Demo");
    expect(defaultArchiveName(null)).toBe(archiveUntitledName());
  });

  it("migrates the legacy demo archive name to Demo", () => {
    expect(preferredArchiveName("locomotion-session-" + DEMO_BUNDLE_NAME, DEMO_BUNDLE_NAME)).toBe("Demo");
    expect(preferredArchiveName("UAL1", DEMO_BUNDLE_NAME)).toBe("UAL1");
  });

  it("adds a suffix when the name is already used", () => {
    const entries = [summary("walk")];
    expect(uniqueArchiveName("walk", entries)).toBe("walk (2)");
    expect(uniqueArchiveName("walk", entries, "archive-test")).toBe("walk");
  });
});

describe("archive store", () => {
  beforeEach(reset);

  it("creates an archive on the first save", () => {
    const result = useStudioStore.getState().saveCurrentArchive();
    expect(result.ok).toBe(true);
    const state = useStudioStore.getState();
    expect(state.archive.id).not.toBeNull();
    expect(state.archive.name).toBe(archiveUntitledName());
    expect(state.persistence.dirty).toBe(false);
    expect(listArchives()).toHaveLength(1);
  });

  it("saves as, renames, opens, and deletes archives", () => {
    useStudioStore.getState().saveCurrentArchive();
    const first = useStudioStore.getState().archive;
    const saved = useStudioStore.getState().saveArchiveAs("我的存档");
    expect(saved.ok).toBe(true);
    const second = useStudioStore.getState().archive;
    expect(second.name).toBe("我的存档");
    expect(second.id).not.toBe(first.id);
    expect(listArchives()).toHaveLength(2);

    expect(useStudioStore.getState().renameArchive(second.id ?? "", "重命名").ok).toBe(true);
    expect(useStudioStore.getState().archive.name).toBe("重命名");

    expect(useStudioStore.getState().openArchive(first.id ?? "").ok).toBe(true);
    expect(useStudioStore.getState().archive.id).toBe(first.id);

    expect(useStudioStore.getState().deleteArchive(first.id ?? "").ok).toBe(true);
    expect(useStudioStore.getState().archive.id).toBeNull();
    expect(useStudioStore.getState().archive.name).toBe(archiveUntitledName());
    expect(listArchives()).toHaveLength(1);
  });

  it("imports a session file as a new archive", async () => {
    const document = buildSessionDocument(buildCurrentSnapshot());
    const file = new File([JSON.stringify(document)], "imported-archive.json", { type: "application/json" });
    const result = await useStudioStore.getState().importSessionFile(file);
    expect(result.ok).toBe(true);
    expect(useStudioStore.getState().archive.name).toBe("imported-archive");
    expect(listArchives().some((entry) => entry.name === "imported-archive")).toBe(true);
  });

  it("drops stale index entries whose stored document no longer parses", () => {
    useStudioStore.getState().saveCurrentArchive();
    const id = useStudioStore.getState().archive.id;
    if (id === null) throw new Error("missing archive id");
    const key = "locomotion-studio/archive/item/" + id;
    const raw = JSON.parse(storage.getItem(key) ?? "{}") as { document?: { schema?: string } };
    if (raw.document !== undefined) raw.document.schema = "locomotion-studio/1.2";
    storage.setItem(key, JSON.stringify(raw));
    expect(listArchives()).toHaveLength(0);
    expect(purgeStaleArchives()).toBe(1);
    expect(storage.getItem(key)).toBeNull();
  });

  it("restores the active archive instead of the legacy last session", () => {
    useStudioStore.getState().saveCurrentArchive();
    const saved = useStudioStore.getState().archive;
    expect(saved.id).not.toBeNull();
    expect(readArchive(saved.id ?? "")).not.toBeNull();

    useStudioStore.setState(useStudioStore.getInitialState(), true);
    useStudioStore.getState().restoreSavedSession();
    expect(useStudioStore.getState().archive.id).toBe(saved.id);
    expect(useStudioStore.getState().archive.name).toBe(saved.name);
  });
});
}

// ---- state-store ----
{
function reset(): void {
  useStudioStore.setState(useStudioStore.getInitialState(), true);
}

/** Minimal asset metadata for clip-scoped generation selection. */
function testAssetMeta(): AssetMeta {
  return {
    name: "test",
    format: "glb",
    fileSize: 1,
    fingerprint: "sha256:test",
    sourceUpAxis: "Y",
    detectedUnitScale: 1,
    appliedUnitScale: 1,
    meshCount: 0,
    materialCount: 0,
    boneCount: 0,
    vertexCount: 0,
    clips: [
      { name: "Walk_Fwd_Loop", duration: 1.33, trackCount: 2 },
      { name: "Idle_Loop", duration: 2, trackCount: 1 },
    ],
    bones: [],
    meshes: [],
    rootNodeName: "root",
    loadedAt: "2026-01-01T00:00:00.000Z",
    extraFiles: [],
  };
}

function walkState() {
  const state = useStudioStore.getState().profile.animations.find((entry) => entry.animId === "Walk_Fwd_Loop");
  if (state === undefined) throw new Error("missing walk animation");
  return state;
}

function walkContactId(index = 0): string {
  const contact = walkState().contacts[index];
  if (contact === undefined) throw new Error("missing walk contact");
  return contact.id;
}

describe("studio store parameter editing", () => {
  beforeEach(reset);

  it("writes a contact impulse component and marks the profile dirty", () => {
    const animationId = walkState().id;
    const contactId = walkContactId(0);
    const result = useStudioStore.getState().updateProfileParam(
      "contact.impulseForward",
      { animationId, contactId },
      42,
    );
    expect(result.ok).toBe(true);
    const walk = walkState();
    expect(walk.contacts[0]?.impulse[0]).toBeCloseTo(42, 4);
    expect(walk.contacts[1]?.impulse[0]).toBeCloseTo(157, 4);
    expect(useStudioStore.getState().persistence.dirty).toBe(true);
  });

  it("rejects values outside the catalog range with a readable reason", () => {
    const animationId = walkState().id;
    const contactId = walkContactId(0);
    const result = useStudioStore.getState().updateProfileParam(
      "contact.onset",
      { animationId, contactId },
      -1.4,
    );
    expect(result.ok).toBe(false);
    expect(result.message).toContain("0");
    expect(walkState().contacts[0]?.onset).toBeCloseTo(0.08, 4);
  });

  it("keeps mass changes and surfaces them in design checks", () => {
    useStudioStore.getState().updateProfileParam("character.mass", {}, 60);
    const state = useStudioStore.getState();
    expect(state.profile.character.mass).toBeCloseTo(60, 4);
    const report = evaluateLoadChecks({ profile: state.profile, tuning: state.tuning, gravityMps2: state.settings.gravityMps2 });
    const walkId = walkState().id;
    expect(report.derived[walkId]?.coneUsePeak ?? 0).toBeGreaterThan(1);
  });

  it("creates one animation row per clip and reuses it", () => {
    const before = useStudioStore.getState().profile.animations.length;
    useStudioStore.getState().syncAnimationForClip("Sprint_Loop");
    expect(useStudioStore.getState().profile.animations.length).toBe(before + 1);
    useStudioStore.getState().syncAnimationForClip("Sprint_Loop");
    expect(useStudioStore.getState().profile.animations.length).toBe(before + 1);
  });

  it("selects only existing rows when the timeline switches clips", () => {
    const before = useStudioStore.getState().profile.animations.length;
    useStudioStore.getState().selectAnimationForClip("Walk_L_Loop");
    expect(useStudioStore.getState().profile.animations.length).toBe(before);
    expect(useStudioStore.getState().activeAnimationId).toBeNull();
    expect(useStudioStore.getState().persistence.dirty).toBe(false);
    useStudioStore.getState().selectAnimationForClip("Walk_Fwd_Loop");
    expect(useStudioStore.getState().activeAnimationId).toBe(walkState().id);
  });

  it("syncs the generation range to the asset clips without touching the export range", () => {
    useStudioStore.getState().assetReady(testAssetMeta());
    expect(useStudioStore.getState().generateSelection).toEqual(["Walk_Fwd_Loop", "Idle_Loop"]);
    expect(useStudioStore.getState().exportSelection).toEqual([]);
    useStudioStore.getState().toggleGenerateClip("Walk_Fwd_Loop");
    expect(useStudioStore.getState().generateSelection).toEqual(["Idle_Loop"]);
    useStudioStore.getState().setGenerateSelection(["Idle_Loop", "Missing"]);
    expect(useStudioStore.getState().generateSelection).toEqual(["Idle_Loop"]);
  });

  it("applies a manual loop correction to the clip and preview immediately", () => {
    useStudioStore.getState().setActiveClip("Walk_Fwd_Loop", 0, 1.33);
    expect(useStudioStore.getState().clip.loop).toBe(true);
    useStudioStore.getState().setClipLoopOverride("once");
    expect(useStudioStore.getState().clipLoopOverrides).toEqual({ Walk_Fwd_Loop: "once" });
    expect(useStudioStore.getState().clip.loop).toBe(false);
    expect(useStudioStore.getState().playback.loopMode).toBe("once");
    const snapshot = buildCurrentSnapshot();
    expect(snapshot.clipLoopOverrides).toEqual({ Walk_Fwd_Loop: "once" });
    useStudioStore.getState().setClipLoopOverride("auto");
    expect(useStudioStore.getState().clipLoopOverrides).toEqual({});
    expect(useStudioStore.getState().clip.loop).toBe(true);
    expect(useStudioStore.getState().playback.loopMode).toBe("loop");
  });

  it("tracks and clears a generation run", () => {
    useStudioStore.getState().beginGeneration(3);
    useStudioStore.getState().reportGenerationProgress(2, "Walk_Fwd_Loop");
    expect(useStudioStore.getState().generation).toEqual({
      status: "running",
      completed: 2,
      total: 3,
      currentAnimId: "Walk_Fwd_Loop",
    });
    useStudioStore.getState().endGeneration();
    expect(useStudioStore.getState().generation.status).toBe("idle");
  });

  it("defaults to the generate tab and makes generated parameters the new defaults", () => {
    expect(useStudioStore.getState().ui.leftTab).toBe("generate");
    const binding = { ...walkState().binding, contactIndices: { left: [0], right: [0] } };
    const contact = {
      ...walkState().contacts[0]!,
      onset: 0.12,
      impulse: [44, 0, 0] as [number, number, number],
    };
    useStudioStore.getState().applyGeneratedAnimation("Generated_Clip", [contact], binding);
    const generated = useStudioStore.getState().profile.animations.find((entry) => entry.animId === "Generated_Clip");
    expect(generated?.contacts).toHaveLength(1);
    expect(generated?.binding.strideM).toBeCloseTo(binding.strideM, 6);
    expect(generated?.defaults?.contacts[0]?.impulse[0]).toBe(44);
    expect(generated?.autoGenerated).toBe(true);
    expect(generated?.defaults?.autoGenerated).toBe(true);
    expect(useStudioStore.getState().persistence.dirty).toBe(true);

    const generatedId = generated!.id;
    const generatedContactId = generated!.contacts[0]!.id;
    useStudioStore.getState().updateProfileParam("contact.impulseForward", { animationId: generatedId, contactId: generatedContactId }, 50);
    expect(useStudioStore.getState().profile.animations.find((entry) => entry.id === generatedId)?.contacts[0]?.impulse[0]).toBe(50);
    expect(useStudioStore.getState().profile.animations.find((entry) => entry.id === generatedId)?.autoGenerated).toBe(false);
    useStudioStore.getState().resetParamGroup("animation");
    expect(useStudioStore.getState().profile.animations.find((entry) => entry.id === generatedId)?.contacts[0]?.impulse[0]).toBe(44);
    expect(useStudioStore.getState().profile.animations.find((entry) => entry.id === generatedId)?.autoGenerated).toBe(true);
  });

  it("stores the analysis loop mode and repairs a restored one-shot row", () => {
    const binding = { ...walkState().binding, contactIndices: { left: [0], right: [0] } };
    const contact = { ...walkState().contacts[0]! };
    useStudioStore.getState().applyGeneratedAnimation("Jog_Fwd_Enter", [contact], binding, "once");
    const generated = useStudioStore.getState().profile.animations.find((entry) => entry.animId === "Jog_Fwd_Enter");
    expect(generated?.loopMode).toBe("once");

    // Old sessions stored the row before the loop mode was derived from the clip.
    const snapshot = buildCurrentSnapshot();
    const row = snapshot.profile.animations.find((entry) => entry.animId === "Jog_Fwd_Enter");
    if (row === undefined) throw new Error("missing generated row");
    row.loopMode = "loop";
    useStudioStore.getState().applySessionSnapshot(snapshot);
    expect(
      useStudioStore.getState().profile.animations.find((entry) => entry.animId === "Jog_Fwd_Enter")?.loopMode,
    ).toBe("once");
  });

  it("sets a contact delivery shape", () => {
    const animationId = walkState().id;
    const contactId = walkContactId(0);
    useStudioStore.getState().setContactShape(animationId, contactId, [-0.2, 0.3, 0.7, 1]);
    expect(walkState().contacts[0]?.shape).toEqual([-0.2, 0.3, 0.7, 1]);
  });

  it("resets a parameter group back to defaults", () => {
    const animationId = walkState().id;
    const contactId = walkContactId(0);
    useStudioStore.getState().setContactShape(animationId, contactId, [-0.2, 0.3, 0.7, 1]);
    useStudioStore.getState().resetParamGroup("animation");
    expect(walkState().contacts[0]?.shape).toEqual([1]);
  });

  it("keeps the measured sole report through every reset action", () => {
    const sole = useStudioStore.getState().rig.sole;
    useStudioStore.getState().setSoleReport({
      left: { ...sole.left, method: "skinned-vertices", offsetM: -0.103, pointCount: 8 },
      right: { ...sole.right, method: "skinned-vertices", offsetM: -0.103, pointCount: 8 },
    });
    useStudioStore.getState().resetParamGroup("foot");
    expect(useStudioStore.getState().rig.sole.left.offsetM).toBeCloseTo(-0.103, 6);
    useStudioStore.getState().resetParametersForNewAsset();
    expect(useStudioStore.getState().rig.sole.right.offsetM).toBeCloseTo(-0.103, 6);
    expect(useStudioStore.getState().rig.sole.left.method).toBe("skinned-vertices");
  });

  it("resets one sole fallback offset to the measured baseline", () => {
    const sole = useStudioStore.getState().rig.sole;
    useStudioStore.getState().setSoleReport({
      left: { ...sole.left, method: "skinned-vertices", offsetM: -0.103, pointCount: 8 },
      right: { ...sole.right, method: "skinned-vertices", offsetM: -0.103, pointCount: 8 },
    });
    useStudioStore.getState().setSoleOffset("left", -0.05);
    expect(useStudioStore.getState().rig.sole.left.offsetM).toBeCloseTo(-0.05, 6);
    expect(useStudioStore.getState().rig.soleBaseline.left.offsetM).toBeCloseTo(-0.103, 6);
    useStudioStore.getState().resetSoleOffset("left");
    expect(useStudioStore.getState().rig.sole.left.offsetM).toBeCloseTo(-0.103, 6);
    expect(useStudioStore.getState().rig.sole.right.offsetM).toBeCloseTo(-0.103, 6);
    expect(useStudioStore.getState().persistence.dirty).toBe(true);
  });

  it("validates analysis settings and the editable project friction", () => {
    expect(useStudioStore.getState().updateAnalysisSetting("sampleRateHz", 240).ok).toBe(true);
    expect(useStudioStore.getState().settings.sampleRateHz).toBe(240);
    expect(useStudioStore.getState().updateAnalysisSetting("sampleRateHz", 5).ok).toBe(false);
    expect(useStudioStore.getState().updateTuning("muStatic", 0.8).ok).toBe(true);
    expect(useStudioStore.getState().tuning.muStatic).toBe(0.8);
    // Terrain limits and the stop speed are no longer editable project values.
    expect(useStudioStore.getState().updateTuning("stopSpeedMps", 0.1).ok).toBe(false);
  });

  it("starts both side panels and the timeline rail at one width", () => {
    useStudioStore.getState().resetWindowLayout();
    const ui = useStudioStore.getState().ui;
    expect(ui.leftWidth).toBe(ui.rightWidth);
    expect(ui.rightWidth).toBe(ui.railWidth);
  });

  it("round-trips through the session document", () => {
    const animationId = walkState().id;
    const contactId = walkContactId(1);
    useStudioStore.getState().updateProfileParam("contact.onset", { animationId, contactId }, 0.11);
    useStudioStore.getState().updateAnalysisSetting("sampleRateHz", 180);
    useStudioStore.getState().updatePreview({
      showWorldAxes: false,
      showModelAxes: true,
      gridCellSizeM: 1,
      showGroundGrid: false,
      orthographicView: true,
      unlitRendering: true,
      showBones: true,
    });
    const document = buildSessionDocument(buildCurrentSnapshot());
    const parsed = parseSessionDocument(JSON.stringify(document));
    expect(parsed.ok).toBe(true);
    const restored = parsed.snapshot;
    expect(restored).toBeDefined();
    if (restored === undefined) return;
    const walk = restored.profile.animations.find((entry) => entry.animId === "Walk_Fwd_Loop");
    expect(walk?.contacts[1]?.onset).toBeCloseTo(0.11, 4);
    expect(restored.settings.sampleRateHz).toBe(180);
    expect(restored.preview.showWorldAxes).toBe(false);
    expect(restored.preview.showModelAxes).toBe(true);
    expect(restored.preview.gridCellSizeM).toBe(1);
    expect(restored.preview.showGroundGrid).toBe(false);
    expect(restored.preview.orthographicView).toBe(true);
    expect(restored.preview.unlitRendering).toBe(true);
    expect(restored.preview.showBones).toBe(true);
  });
});

function selectedWalk(): void {
  const animation = walkState();
  if (!useStudioStore.getState().exportSelection.includes(animation.id)) {
    useStudioStore.getState().toggleExportAnimation(animation.id);
  }
}

describe("movement data file export", () => {
  beforeEach(reset);

  it("writes the file through a chosen save handle and records the file name", async () => {
    selectedWalk();
    let written = "";
    const handle = {
      name: "designer-profile.toml",
      createWritable: async () => ({
        write: async (text: string) => { written = text; },
        close: async () => {},
      }),
    };
    const result = await useStudioStore.getState().exportProfileToFileHandle(handle);
    expect(result.ok).toBe(true);
    expect(written).toContain('format = "cbl.profile"');
    expect(written).toContain('[anim."Walk_Fwd_Loop".left.0]');
    expect(useStudioStore.getState().exportInfo.lastExportName).toBe("designer-profile.toml");
    expect(useStudioStore.getState().exportInfo.message).toBe("Exported the motion profile file.");
  });

  it("reports a write failure without recording an export", async () => {
    selectedWalk();
    const handle = {
      name: "blocked.toml",
      createWritable: async () => { throw new Error("denied"); },
    };
    const result = await useStudioStore.getState().exportProfileToFileHandle(handle);
    expect(result.ok).toBe(false);
    expect(result.message).toContain("denied");
    expect(useStudioStore.getState().exportInfo.lastExportName).toBeNull();
  });
});
}
