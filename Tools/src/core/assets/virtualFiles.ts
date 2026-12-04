import type { AssetFormat } from "../../types/asset";
import { t } from "../../i18n";

/** One file of the in-memory import set. */
export interface VirtualFileEntry {
  file: File;
  /** Lower-case relative path with forward slashes. */
  pathKey: string;
}

/** Case-insensitive virtual file map built from the picked or dropped files. */
export interface VirtualFileMap {
  entries: VirtualFileEntry[];
  totalBytes: number;
  /** Resolve a URI referenced by a file, relative to that file's directory. */
  resolve: (uri: string, fromPath: string) => File | null;
}

/** Supported container extensions and the format they map to. */
const FORMAT_BY_EXTENSION: ReadonlyMap<string, AssetFormat> = new Map([
  ["glb", "glb"],
  ["gltf", "gltf"],
  ["fbx", "fbx"],
]);

/** Primary-file priority. A GLB wins because it cannot have missing dependencies. */
const FORMAT_PRIORITY: Record<AssetFormat, number> = { glb: 0, gltf: 1, fbx: 2 };

/** Extension of a file name, lower-case, without the dot. */
export function extensionOf(name: string): string {
  const dot = name.lastIndexOf(".");
  return dot === -1 ? "" : name.slice(dot + 1).toLowerCase();
}

/** Container format of a file name, or null when the extension is unsupported. */
export function formatOf(name: string): AssetFormat | null {
  const extension = extensionOf(name);
  return extension.length === 0 ? null : FORMAT_BY_EXTENSION.get(extension) ?? null;
}

/** Use forward slashes so Windows and POSIX relative paths compare equal. */
function toSlashes(value: string): string {
  return value.replace(/\\/g, "/");
}

/** Lower-case path key used by the map. */
export function normalizeRelativePath(value: string): string {
  return toSlashes(value).replace(/^\.\//, "").toLowerCase();
}

/** Base name of a path. */
export function baseName(value: string): string {
  const slashed = toSlashes(value);
  const index = slashed.lastIndexOf("/");
  return index === -1 ? slashed : slashed.slice(index + 1);
}

/** Directory part of a path, empty for a bare file name. */
function directoryOf(value: string): string {
  const slashed = toSlashes(value);
  const index = slashed.lastIndexOf("/");
  return index === -1 ? "" : slashed.slice(0, index);
}

/** Relative path of a picked file, honoring folder drops and the folder picker. */
function relativePathOf(file: File): string {
  const extended = file as File & { relativePath?: unknown; webkitRelativePath?: unknown };
  if (typeof extended.relativePath === "string" && extended.relativePath.length > 0) return extended.relativePath;
  if (typeof extended.webkitRelativePath === "string" && extended.webkitRelativePath.length > 0) return extended.webkitRelativePath;
  return file.name;
}

/** Decode a URI and drop its query and fragment parts. */
function decodeUri(uri: string): string {
  const stripped = uri.split("?")[0].split("#")[0];
  try {
    return decodeURIComponent(stripped);
  } catch {
    return stripped;
  }
}

/** Join and collapse the `.` and `..` segments of a relative path. */
function normalizeSegments(...parts: string[]): string {
  const segments: string[] = [];
  for (const part of parts) {
    for (const segment of toSlashes(part).split("/")) {
      if (segment.length === 0 || segment === ".") continue;
      if (segment === "..") {
        segments.pop();
        continue;
      }
      segments.push(segment);
    }
  }
  return segments.join("/").toLowerCase();
}

/** Build the in-memory file map. Nothing is uploaded; File handles stay local. */
export function createVirtualFileMap(files: File[]): VirtualFileMap {
  const entries: VirtualFileEntry[] = [];
  const byPath = new Map<string, File>();
  const byBaseName = new Map<string, File>();
  for (const file of files) {
    const pathKey = normalizeRelativePath(toSlashes(relativePathOf(file)));
    entries.push({ file, pathKey });
    if (!byPath.has(pathKey)) byPath.set(pathKey, file);
    const baseKey = baseName(pathKey);
    if (!byBaseName.has(baseKey)) byBaseName.set(baseKey, file);
  }
  const totalBytes = files.reduce((total, file) => total + file.size, 0);
  const resolve = (uri: string, fromPath: string): File | null => {
    if (uri.length === 0) return null;
    const normalized = toSlashes(decodeUri(uri));
    const fromDirectory = directoryOf(toSlashes(fromPath));
    const candidates: string[] = [];
    if (normalized.startsWith("/")) candidates.push(normalizeSegments(normalized));
    candidates.push(normalizeSegments(fromDirectory, normalized));
    candidates.push(normalizeSegments(normalized));
    for (const candidate of candidates) {
      const hit = byPath.get(candidate);
      if (hit !== undefined) return hit;
    }
    // Loose imports commonly drop the folder structure, so fall back to the base name.
    return byBaseName.get(baseName(normalized).toLowerCase()) ?? null;
  };
  return { entries, totalBytes, resolve };
}

/** The chosen primary file plus any import warnings. */
export interface PrimaryFileSelection {
  file: File;
  format: AssetFormat;
  warnings: string[];
}

/** Pick the primary file: .glb, then .gltf, then .fbx; the first match wins. */
export function selectPrimaryFile(files: File[]): PrimaryFileSelection | null {
  const candidates = files
    .map((file, index) => ({ file, index, format: formatOf(file.name) }))
    .filter((entry): entry is { file: File; index: number; format: AssetFormat } => entry.format !== null)
    .sort((left, right) => FORMAT_PRIORITY[left.format] - FORMAT_PRIORITY[right.format] || left.index - right.index);
  const primary = candidates[0];
  if (primary === undefined) return null;
  const warnings: string[] = [];
  if (candidates.length > 1) {
    const ignored = candidates.slice(1).map((entry) => entry.file.name).join(t("asset-list-separator"));
    warnings.push(t("asset-warning-multiple-primaries", { primary: primary.file.name, ignored }));
  }
  return { file: primary.file, format: primary.format, warnings };
}
