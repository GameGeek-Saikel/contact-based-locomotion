import { nowIso } from "../../lib/misc";
import { i18n, t } from "../../i18n";
import { DEMO_BUNDLE_NAME } from "../assets/demoClips";
import { buildSessionDocument, parseSessionDocument } from "./service";
import type { SessionDocument } from "./service";

/** File extension every downloadable archive file uses. */
export const ARCHIVE_EXTENSION = ".json";

/** Name shown before the first archive exists. The extension is not part of the display name. */
export function archiveUntitledName(): string {
  return t("session-archive-untitled");
}

/** True when the name is the untitled placeholder in any loaded locale. */
export function isUntitledArchiveName(name: string): boolean {
  return i18n
    .query({ namespace: "cbl-studio", clan: "studio" })
    .some((record) => record.id === "session-archive-untitled" && (record.target ?? record.source) === name);
}

const INDEX_KEY = "locomotion-studio/archive/index";
const ITEM_PREFIX = "locomotion-studio/archive/item/";
const ACTIVE_KEY = "locomotion-studio/archive/active";

/** One archive row shown in the save menu. */
export interface ArchiveSummary {
  id: string;
  name: string;
  createdAt: string;
  updatedAt: string;
  assetName: string | null;
  /** Asset fingerprint the archive belongs to, or null for an asset-free save. */
  assetFingerprint: string | null;
}

/** A summary plus the session document it stores. */
export interface ArchiveRecord extends ArchiveSummary {
  document: SessionDocument;
}

/** Serialized form written under one archive key. */
interface StoredArchive {
  name: string;
  createdAt: string;
  updatedAt: string;
  document: SessionDocument;
}

/** Result of a storage write that can fail for quota or availability reasons. */
export interface ArchiveWriteResult {
  ok: boolean;
  message?: string;
}

function readStorage(key: string): string | null {
  try {
    return window.localStorage.getItem(key);
  } catch {
    return null;
  }
}

function writeStorage(key: string, value: string): string | null {
  try {
    window.localStorage.setItem(key, value);
    return null;
  } catch (error) {
    return error instanceof Error ? error.message : String(error);
  }
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null;
}

function parseStoredArchive(raw: string | null): StoredArchive | null {
  if (raw === null) return null;
  let parsed: unknown;
  try {
    parsed = JSON.parse(raw) as unknown;
  } catch {
    return null;
  }
  if (!isRecord(parsed)) return null;
  const name = typeof parsed.name === "string" ? parsed.name : null;
  const createdAt = typeof parsed.createdAt === "string" ? parsed.createdAt : null;
  const updatedAt = typeof parsed.updatedAt === "string" ? parsed.updatedAt : null;
  if (name === null || createdAt === null || updatedAt === null) return null;
  const document = parsed.document;
  if (!isRecord(document)) return null;
  const session = parseSessionDocument(JSON.stringify(document));
  if (!session.ok || session.snapshot === undefined) return null;
  return {
    name,
    createdAt,
    updatedAt,
    document: buildSessionDocument(session.snapshot),
  };
}

function isSummary(value: unknown): value is ArchiveSummary {
  if (!isRecord(value)) return false;
  return (
    typeof value.id === "string" &&
    typeof value.name === "string" &&
    typeof value.createdAt === "string" &&
    typeof value.updatedAt === "string" &&
    (typeof value.assetName === "string" || value.assetName === null) &&
    (typeof value.assetFingerprint === "string" || value.assetFingerprint === null || value.assetFingerprint === undefined)
  );
}

function readIndex(): ArchiveSummary[] | null {
  const raw = readStorage(INDEX_KEY);
  if (raw === null) return null;
  try {
    const parsed = JSON.parse(raw) as unknown;
    if (!Array.isArray(parsed)) return null;
    return parsed
      .filter(isSummary)
      .map((entry) => ({
        ...entry,
        name: preferredArchiveName(normalizeArchiveName(entry.name), entry.assetName),
        assetFingerprint: entry.assetFingerprint ?? null,
      }));
  } catch {
    return null;
  }
}

function writeIndex(entries: ArchiveSummary[]): string | null {
  return writeStorage(INDEX_KEY, JSON.stringify(entries));
}

function sortByUpdatedDesc(entries: ArchiveSummary[]): ArchiveSummary[] {
  return [...entries].sort((left, right) => right.updatedAt.localeCompare(left.updatedAt));
}

/**
 * On-disk archives created before the demo bundle got its short name still carry the old
 * "locomotion-session-..." prefix. They display as Demo and are rewritten on the next save.
 */
export function preferredArchiveName(name: string, assetName: string | null): string {
  if (assetName === DEMO_BUNDLE_NAME && name.startsWith("locomotion-session-")) return "Demo";
  return name;
}

function scanItems(): ArchiveSummary[] {
  const entries: ArchiveSummary[] = [];
  try {
    for (let index = 0; index < window.localStorage.length; index += 1) {
      const key = window.localStorage.key(index);
      if (key === null || !key.startsWith(ITEM_PREFIX)) continue;
      const id = key.slice(ITEM_PREFIX.length);
      const item = parseStoredArchive(readStorage(key));
      if (item === null) continue;
      entries.push({
        id,
        name: preferredArchiveName(normalizeArchiveName(item.name), item.document.asset?.name ?? null),
        createdAt: item.createdAt,
        updatedAt: item.updatedAt,
        assetName: item.document.asset?.name ?? null,
        assetFingerprint: item.document.asset?.fingerprint ?? null,
      });
    }
  } catch {
    return sortByUpdatedDesc(entries);
  }
  return sortByUpdatedDesc(entries);
}

/** Delete archives whose stored document cannot be parsed by the current schema. */
export function purgeStaleArchives(): number {
  let removed = 0;
  try {
    const staleKeys: string[] = [];
    for (let index = 0; index < window.localStorage.length; index += 1) {
      const key = window.localStorage.key(index);
      if (key === null || !key.startsWith(ITEM_PREFIX)) continue;
      if (parseStoredArchive(readStorage(key)) === null) staleKeys.push(key);
    }
    for (const key of staleKeys) {
      window.localStorage.removeItem(key);
      removed += 1;
    }
    writeIndex(scanItems());
  } catch {
    return removed;
  }
  return removed;
}

/** List archives, newest first. Falls back to scanning item keys when the index is missing or stale. */
export function listArchives(): ArchiveSummary[] {
  const indexed = readIndex();
  if (indexed === null) return scanItems();
  const valid = indexed.filter((entry) => parseStoredArchive(readStorage(ITEM_PREFIX + entry.id)) !== null);
  return valid.length === indexed.length ? sortByUpdatedDesc(valid) : scanItems();
}

/** Load one archive and validate its session document. */
export function readArchive(id: string): ArchiveRecord | null {
  const item = parseStoredArchive(readStorage(ITEM_PREFIX + id));
  if (item === null) return null;
  return {
    id,
    name: preferredArchiveName(normalizeArchiveName(item.name), item.document.asset?.name ?? null),
    createdAt: item.createdAt,
    updatedAt: item.updatedAt,
    assetName: item.document.asset?.name ?? null,
    assetFingerprint: item.document.asset?.fingerprint ?? null,
    document: item.document,
  };
}

/** Create or overwrite an archive. The original creation time is preserved. */
export function writeStoredArchive(id: string, name: string, document: SessionDocument): ArchiveWriteResult {
  const previous = parseStoredArchive(readStorage(ITEM_PREFIX + id));
  const now = nowIso();
  const storedName = normalizeArchiveName(name);
  const item: StoredArchive = {
    name: storedName,
    createdAt: previous?.createdAt ?? now,
    updatedAt: now,
    document,
  };
  const writeError = writeStorage(ITEM_PREFIX + id, JSON.stringify(item));
  if (writeError !== null) return { ok: false, message: writeError };
  const summary: ArchiveSummary = {
    id,
    name: storedName,
    createdAt: item.createdAt,
    updatedAt: item.updatedAt,
    assetName: document.asset?.name ?? null,
    assetFingerprint: document.asset?.fingerprint ?? null,
  };
  const entries = listArchives().filter((entry) => entry.id !== id);
  entries.push(summary);
  const indexError = writeIndex(entries);
  return indexError === null ? { ok: true } : { ok: false, message: indexError };
}

/** Rename an existing archive without touching its saved session data. */
export function renameStoredArchive(id: string, name: string): ArchiveWriteResult {
  const previous = parseStoredArchive(readStorage(ITEM_PREFIX + id));
  if (previous === null) return { ok: false, message: t("session-archive-missing") };
  const storedName = normalizeArchiveName(name);
  const item: StoredArchive = { ...previous, name: storedName };
  const writeError = writeStorage(ITEM_PREFIX + id, JSON.stringify(item));
  if (writeError !== null) return { ok: false, message: writeError };
  const entries = listArchives().map((entry) => (entry.id === id ? { ...entry, name: storedName } : entry));
  const indexError = writeIndex(entries);
  return indexError === null ? { ok: true } : { ok: false, message: indexError };
}

/** Delete an archive and clear the active pointer when it pointed at this archive. */
export function deleteStoredArchive(id: string): ArchiveWriteResult {
  try {
    window.localStorage.removeItem(ITEM_PREFIX + id);
  } catch (error) {
    return { ok: false, message: error instanceof Error ? error.message : String(error) };
  }
  const entries = listArchives().filter((entry) => entry.id !== id);
  const indexError = writeIndex(entries);
  if (readActiveArchiveId() === id) writeActiveArchiveId(null);
  return indexError === null ? { ok: true } : { ok: false, message: indexError };
}

/** Id of the archive the header and autosave currently point at. */
export function readActiveArchiveId(): string | null {
  const id = readStorage(ACTIVE_KEY);
  return id !== null && id.length > 0 ? id : null;
}

/** Remember which archive should open on the next launch. */
export function writeActiveArchiveId(id: string | null): void {
  try {
    if (id === null) window.localStorage.removeItem(ACTIVE_KEY);
    else window.localStorage.setItem(ACTIVE_KEY, id);
  } catch {
    // Storage can be unavailable; the archive itself is still readable.
  }
}

/** Build a display name from a source asset name. The demo bundle is always "Demo". */
export function defaultArchiveName(assetName: string | null): string {
  if (assetName === null) return archiveUntitledName();
  if (assetName === DEMO_BUNDLE_NAME) return "Demo";
  const stem = assetName.replace(/\.[^.]+$/, "").trim();
  return stem.length > 0 ? stem : archiveUntitledName();
}

/** Trim, remove the JSON suffix, replace characters a file name cannot contain. */
export function normalizeArchiveName(raw: string): string {
  const withoutExtension = raw.trim().replace(/\.json$/i, "");
  const cleaned = withoutExtension
    .replace(/[\\/:*?"<>|\u0000-\u001f]/g, "-")
    .replace(/\s+/g, " ")
    .slice(0, 120);
  return cleaned.length === 0 ? archiveUntitledName() : cleaned;
}

/** Append the JSON extension for a download; the UI stores names without it. */
export function archiveFileName(name: string): string {
  const display = normalizeArchiveName(name);
  return display + ARCHIVE_EXTENSION;
}

/** Append a numeric suffix when another archive already uses the same name. */
export function uniqueArchiveName(name: string, entries: readonly ArchiveSummary[], exceptId?: string): string {
  const display = normalizeArchiveName(name);
  const taken = new Set(
    entries
      .filter((entry) => entry.id !== exceptId)
      .map((entry) => normalizeArchiveName(entry.name).toLowerCase()),
  );
  if (!taken.has(display.toLowerCase())) return display;
  let suffix = 2;
  while (taken.has((display + " (" + suffix + ")").toLowerCase())) suffix += 1;
  return display + " (" + suffix + ")";
}
