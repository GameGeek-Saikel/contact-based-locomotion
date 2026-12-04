import { beforeEach, describe, expect, it } from "vitest";
import {
  archiveFileName,
  archiveUntitledName,
  defaultArchiveName,
  listArchives,
  normalizeArchiveName,
  preferredArchiveName,
  purgeStaleArchives,
  readArchive,
  uniqueArchiveName,
} from "../core/session/archive";
import { DEMO_BUNDLE_NAME } from "../core/assets/demoClips";
import type { ArchiveSummary } from "../core/session/archive";
import { buildCurrentSnapshot, useStudioStore } from "../state/studioStore";
import { buildSessionDocument } from "../core/session/service";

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
