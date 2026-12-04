import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import type { GLTF } from "three/examples/jsm/loaders/GLTFLoader.js";
import { FBXLoader } from "three/examples/jsm/loaders/FBXLoader.js";
import { MeshoptDecoder } from "three/examples/jsm/libs/meshopt_decoder.module.js";
import type {
  AssetFormat,
  AssetMeta,
  BoneInfo,
  ClipInfo,
  ImportError,
  ImportOutcome,
  LoadedAsset,
  LoadProgress,
  MeshInfo,
  MissingDependency,
  UpAxis,
} from "../../types/asset";

import type { LoadRequest } from "./api";
import { disposeObject3D } from "./dispose";
import { computeAssetFingerprint } from "./fingerprint";
import type { FingerprintDependency } from "./fingerprint";
import { createVirtualFileMap, selectPrimaryFile } from "./virtualFiles";
import type { VirtualFileMap } from "./virtualFiles";
import { detectUnitAndAxis, measureBox, normalizeScene, toBounds } from "./unitAxis";
import type { NormalizedScene } from "./unitAxis";
import { t } from "../../i18n";

/** Embedded 1x1 transparent PNG used when an optional texture reference is missing. */
const TRANSPARENT_PNG_DATA_URL =
  "data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mP8z8BQDwAEhQGAhKmMIQAAAABJRU5ErkJggg==";

/** glTF extensions that this build has no decoder for, mapped to their message entry. */
const UNSUPPORTED_COMPRESSION_EXTENSIONS: ReadonlyMap<string, string> = new Map([
  ["KHR_draco_mesh_compression", "asset-compression-draco"],
  ["KHR_texture_basisu", "asset-compression-ktx2"],
]);

/** Progress weights for the phases that are reported to the UI. */
const PHASE = {
  readingEnd: 0.3,
  parsingStart: 0.36,
  parsingEnd: 0.82,
  preparing: 0.9,
  done: 1,
} as const;

/** An import error that already knows its structured code. */
class ImportFailure extends Error {
  readonly error: ImportError;

  constructor(error: ImportError) {
    super(error.message);
    this.name = "ImportFailure";
    this.error = error;
  }
}

/** Thrown when the caller aborts the import. */
class AbortedFailure extends Error {
  constructor() {
    super(t("asset-error-cancelled"));
    this.name = "AbortedFailure";
  }
}

type Reporter = (phase: LoadProgress["phase"], file: string, ratio: number) => void;

function importError(
  code: ImportError["code"],
  message: string,
  options?: { detail?: string; missing?: MissingDependency[]; retryable?: boolean },
): ImportError {
  const error: ImportError = { code, message, retryable: options?.retryable ?? false };
  if (options?.detail !== undefined) error.detail = options.detail;
  if (options?.missing !== undefined) error.missing = options.missing;
  return error;
}

function fail(error: ImportError): ImportOutcome {
  return { ok: false, error, previousAssetKept: true };
}

function throwIfAborted(signal?: AbortSignal): void {
  if (signal?.aborted === true) throw new AbortedFailure();
}

/** True in Node, where blob URLs cannot be fetched back by the loaders. */
function isNodeRuntime(): boolean {
  return typeof process !== "undefined" && typeof process.versions.node === "string";
}

function createReporter(request: LoadRequest, totalBytes: number): Reporter {
  const total = Math.max(1, totalBytes);
  return (phase, file, ratio) => {
    const clamped = Math.min(1, Math.max(0, ratio));
    request.onProgress?.({ phase, file, loadedBytes: Math.round(clamped * total), totalBytes: total, ratio: clamped });
  };
}

/** Read a File as an ArrayBuffer, reporting byte progress when FileReader exists. */
function readFileBytes(file: File, onProgress?: (loaded: number) => void): Promise<ArrayBuffer> {
  if (typeof FileReader === "undefined") {
    return file.arrayBuffer().then((buffer) => {
      onProgress?.(file.size);
      return buffer;
    });
  }
  return new Promise<ArrayBuffer>((resolve, reject) => {
    const reader = new FileReader();
    reader.onload = () => {
      if (reader.result instanceof ArrayBuffer) resolve(reader.result);
      else reject(new Error(t("asset-error-read-file", { name: file.name })));
    };
    reader.onerror = () => reject(new Error(t("asset-error-read-file", { name: file.name })));
    if (onProgress !== undefined) reader.onprogress = (event) => onProgress(event.loaded);
    reader.readAsArrayBuffer(file);
  });
}

const BASE64_ALPHABET = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/** Encode bytes as base64 without allocating a giant argument list. */
function encodeBase64(bytes: Uint8Array): string {
  const chunks: string[] = [];
  let chunk = "";
  for (let index = 0; index < bytes.length; index += 3) {
    const first = bytes[index];
    const second = index + 1 < bytes.length ? bytes[index + 1] : 0;
    const third = index + 2 < bytes.length ? bytes[index + 2] : 0;
    const triple = (first << 16) | (second << 8) | third;
    chunk += BASE64_ALPHABET[(triple >> 18) & 0x3f];
    chunk += BASE64_ALPHABET[(triple >> 12) & 0x3f];
    chunk += index + 1 < bytes.length ? BASE64_ALPHABET[(triple >> 6) & 0x3f] : "=";
    chunk += index + 2 < bytes.length ? BASE64_ALPHABET[triple & 0x3f] : "=";
    if (chunk.length >= 8192) {
      chunks.push(chunk);
      chunk = "";
    }
  }
  chunks.push(chunk);
  return chunks.join("");
}

function mimeForFileName(name: string): string {
  const lower = name.toLowerCase();
  if (lower.endsWith(".png")) return "image/png";
  if (lower.endsWith(".jpg") || lower.endsWith(".jpeg")) return "image/jpeg";
  if (lower.endsWith(".webp")) return "image/webp";
  if (lower.endsWith(".ktx2")) return "image/ktx2";
  if (lower.endsWith(".gif")) return "image/gif";
  return "application/octet-stream";
}

function dataUrlForBytes(bytes: Uint8Array, mime: string): string {
  return "data:" + mime + ";base64," + encodeBase64(bytes);
}

/** URLs that three.js loaders may use to read dependency files without touching the network. */
interface DependencyUrls {
  urls: Map<File, string>;
  revoke: () => void;
}

/**
 * Prepare dependency URLs. Browsers use blob URLs, which stay cheap for large buffers, while
 * Node falls back to data URLs because its fetch does not implement the blob protocol.
 */
async function createDependencyUrls(files: File[], primary: File): Promise<DependencyUrls> {
  const urls = new Map<File, string>();
  const created: string[] = [];
  const useBlobUrls = typeof URL.createObjectURL === "function" && !isNodeRuntime();
  for (const file of files) {
    if (file === primary) continue;
    if (useBlobUrls) {
      const url = URL.createObjectURL(file);
      urls.set(file, url);
      created.push(url);
      continue;
    }
    const bytes = await readFileBytes(file);
    urls.set(file, dataUrlForBytes(new Uint8Array(bytes), mimeForFileName(file.name)));
  }
  return {
    urls,
    revoke: () => {
      for (const url of created) URL.revokeObjectURL(url);
    },
  };
}

/** Path key that relative URI resolution starts from. */
function pathOfFile(vfs: VirtualFileMap, file: File): string {
  for (const entry of vfs.entries) {
    if (entry.file === file) return entry.pathKey;
  }
  return file.name;
}

function isEmbeddedUri(uri: string): boolean {
  const prefix = uri.slice(0, 5).toLowerCase();
  return prefix === "data:" || prefix === "blob:";
}

function isRemoteUri(uri: string): boolean {
  return /^[a-z][a-z0-9+.-]*:\/\//i.test(uri) && !isEmbeddedUri(uri);
}

/** Resolve loader URLs against the virtual file map and remember what could not be read. */
function createUrlModifier(
  vfs: VirtualFileMap,
  primaryPath: string,
  urls: Map<File, string>,
  resolvedFiles: Set<File>,
  unresolved: Set<string>,
): (url: string) => string {
  return (url: string): string => {
    if (isEmbeddedUri(url)) return url;
    const file = vfs.resolve(url, primaryPath);
    if (file !== null) {
      const resolved = urls.get(file);
      if (resolved !== undefined) {
        resolvedFiles.add(file);
        return resolved;
      }
    }
    unresolved.add(url);
    return TRANSPARENT_PNG_DATA_URL;
  };
}

/** Read the JSON chunk of a GLB container. */
function readGlbJson(buffer: ArrayBuffer): unknown {
  if (buffer.byteLength < 20) throw new Error(t("asset-error-glb-incomplete"));
  const view = new DataView(buffer);
  if (view.getUint32(0, true) !== 0x46546c67) throw new Error(t("asset-error-glb-magic"));
  const version = view.getUint32(4, true);
  if (version !== 2) throw new Error(t("asset-error-glb-version", { version }));
  const declaredLength = view.getUint32(8, true);
  if (declaredLength > buffer.byteLength) throw new Error(t("asset-error-glb-truncated"));
  let offset = 12;
  while (offset + 8 <= buffer.byteLength) {
    const chunkLength = view.getUint32(offset, true);
    const chunkType = view.getUint32(offset + 4, true);
    const dataStart = offset + 8;
    if (dataStart + chunkLength > buffer.byteLength) break;
    if (chunkType === 0x4e4f534a) {
      const text = new TextDecoder("utf-8").decode(new Uint8Array(buffer, dataStart, chunkLength));
      return JSON.parse(text) as unknown;
    }
    offset = dataStart + chunkLength;
  }
  throw new Error(t("asset-error-glb-no-json"));
}

function decodeGltfText(buffer: ArrayBuffer): string {
  const text = new TextDecoder("utf-8").decode(new Uint8Array(buffer));
  return text.charCodeAt(0) === 0xfeff ? text.slice(1) : text;
}

function readGltfJson(buffer: ArrayBuffer): unknown {
  return JSON.parse(decodeGltfText(buffer)) as unknown;
}

interface GltfBufferReference {
  uri: string | null;
}

interface GltfImageReference {
  uri: string | null;
  embedded: boolean;
}

interface GltfDocument {
  asset?: { version?: unknown };
  buffers?: unknown;
  images?: unknown;
  extensionsUsed?: unknown;
  extensionsRequired?: unknown;
}

function asGltfDocument(json: unknown): GltfDocument {
  if (json === null || typeof json !== "object") throw new Error(t("asset-error-gltf-json"));
  const document = json as GltfDocument;
  const asset = document.asset;
  if (asset === undefined || typeof asset !== "object" || asset === null || typeof asset.version !== "string") {
    throw new Error(t("asset-error-gltf-asset-version-missing"));
  }
  if (!asset.version.startsWith("2.")) throw new Error(t("asset-error-gltf-version", { version: asset.version }));
  return document;
}

function asStringArray(value: unknown): string[] {
  if (!Array.isArray(value)) return [];
  return value.filter((entry): entry is string => typeof entry === "string");
}

function gltfBufferReferences(document: GltfDocument): GltfBufferReference[] {
  if (!Array.isArray(document.buffers)) return [];
  return document.buffers.map((entry) => {
    if (entry === null || typeof entry !== "object") return { uri: null };
    const uri = (entry as { uri?: unknown }).uri;
    return { uri: typeof uri === "string" ? uri : null };
  });
}

function gltfImageReferences(document: GltfDocument): GltfImageReference[] {
  if (!Array.isArray(document.images)) return [];
  return document.images.map((entry) => {
    if (entry === null || typeof entry !== "object") return { uri: null, embedded: false };
    const record = entry as { uri?: unknown; bufferView?: unknown };
    return {
      uri: typeof record.uri === "string" ? record.uri : null,
      embedded: record.bufferView !== undefined && typeof record.bufferView === "number",
    };
  });
}

/** Extensions present in the file that need a decoder this build does not ship. */
function findUnsupportedCompression(document: GltfDocument): string[] {
  const claimed = new Set([...asStringArray(document.extensionsUsed), ...asStringArray(document.extensionsRequired)]);
  const found: string[] = [];
  for (const extension of UNSUPPORTED_COMPRESSION_EXTENSIONS.keys()) {
    if (claimed.has(extension)) found.push(extension);
  }
  return found;
}

interface GltfPreflight {
  missing: MissingDependency[];
  dependencyFiles: File[];
}

/** List the glTF buffers and images that the selected files do not provide. */
function preflightGltfDependencies(
  document: GltfDocument,
  vfs: VirtualFileMap,
  primaryPath: string,
  primaryName: string,
): GltfPreflight {
  const missing: MissingDependency[] = [];
  const seenMissing = new Set<string>();
  const dependencyFiles: File[] = [];
  const seenFiles = new Set<File>();
  const consider = (uri: string | null, kind: MissingDependency["kind"]): void => {
    if (uri === null || isEmbeddedUri(uri)) return;
    const resolved = isRemoteUri(uri) ? null : vfs.resolve(uri, primaryPath);
    if (resolved === null) {
      const key = kind + ":" + uri;
      if (!seenMissing.has(key)) {
        seenMissing.add(key);
        missing.push({ name: uri, referencedBy: primaryName, kind });
      }
      return;
    }
    if (!seenFiles.has(resolved)) {
      seenFiles.add(resolved);
      dependencyFiles.push(resolved);
    }
  };
  for (const buffer of gltfBufferReferences(document)) consider(buffer.uri, "buffer");
  for (const image of gltfImageReferences(document)) {
    if (!image.embedded) consider(image.uri, "image");
  }
  return { missing, dependencyFiles };
}

function describeMissingDependencies(missing: readonly MissingDependency[]): string {
  const labels = missing.slice(0, 8).map((entry) => {
    const kind = entry.kind === "buffer"
      ? t("asset-missing-kind-buffer")
      : entry.kind === "image"
        ? t("asset-missing-kind-image")
        : t("asset-missing-kind-file");
    return t("asset-missing-label", { name: entry.name, kind });
  });
  const suffix = missing.length > 8 ? t("asset-missing-more", { count: missing.length }) : "";
  const remote = missing.some((entry) => isRemoteUri(entry.name));
  const hint = remote
    ? t("asset-missing-hint-remote")
    : t("asset-missing-hint-local");
  return t("asset-missing-report", { labels: labels.join(t("asset-list-separator")), suffix, hint });
}

function unsupportedCompressionError(extensions: readonly string[]): ImportError {
  const names = extensions.map((extension) => {
    const id = UNSUPPORTED_COMPRESSION_EXTENSIONS.get(extension);
    return id === undefined ? extension : t(id);
  });
  return importError(
    "unsupported-compression",
    t("asset-error-unsupported-decoder", { names: names.join(t("asset-list-separator")) }),
    {
      retryable: false,
      detail: t("asset-error-unsupported-decoder-detail"),
    },
  );
}

/** True when FBXLoader already rotated the scene because GlobalSettings declares Z-up. */
function loaderRotatedToYUp(scene: THREE.Object3D): boolean {
  return (
    Math.abs(scene.rotation.x + Math.PI / 2) < 1e-6 &&
    Math.abs(scene.rotation.y) < 1e-6 &&
    Math.abs(scene.rotation.z) < 1e-6
  );
}

const FBX_UP_AXIS_PATTERN = /P: \s*"UpAxis"\s*,\s*"int"\s*,\s*"Integer"\s*,\s*""\s*,\s*(-?\d+)/;
const FBX_UNIT_SCALE_PATTERN = /P: \s*"UnitScaleFactor"\s*,\s*"double"\s*,\s*"Number"\s*,\s*""\s*,\s*([-+]?[0-9.]+(?:[eE][-+]?\d+)?)/;

interface FbxDeclarations {
  upAxis: UpAxis | null;
  /** Meters per unit, or null when the file does not declare it in an ASCII header. */
  unitScale: number | null;
}

/**
 * Read GlobalSettings from an ASCII FBX header. Binary files keep the same properties as
 * length-prefixed records, so they fall back to the bounding-box heuristic instead.
 */
function readFbxDeclarations(bytes: ArrayBuffer): FbxDeclarations {
  const header = new TextDecoder("latin1").decode(new Uint8Array(bytes, 0, Math.min(bytes.byteLength, 262144)));
  let upAxis: UpAxis | null = null;
  const upAxisMatch = header.match(FBX_UP_AXIS_PATTERN);
  if (upAxisMatch !== null) {
    const value = Number.parseInt(upAxisMatch[1], 10);
    if (value === 1) upAxis = "Y";
    else if (value === 2) upAxis = "Z";
  }
  let unitScale: number | null = null;
  const unitScaleMatch = header.match(FBX_UNIT_SCALE_PATTERN);
  if (unitScaleMatch !== null) {
    const value = Number.parseFloat(unitScaleMatch[1]);
    // FBX UnitScaleFactor is the number of centimeters per unit, so 1 means centimeters.
    if (Number.isFinite(value) && value > 0.001 && value < 100000) unitScale = value / 100;
  }
  return { upAxis, unitScale };
}

/** Collect drawable meshes with counts and material names. */
function collectMeshInfo(root: THREE.Object3D): { meshes: MeshInfo[]; materialCount: number; vertexCount: number } {
  const meshes: MeshInfo[] = [];
  const materials = new Set<string>();
  let vertexCount = 0;
  root.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (mesh.isMesh !== true) return;
    const position = mesh.geometry.getAttribute("position");
    const vertices = position === undefined ? 0 : position.count;
    const index = mesh.geometry.getIndex();
    const triangleCount = Math.trunc((index === null ? vertices : index.count) / 3);
    const materialNames: string[] = [];
    for (const material of Array.isArray(mesh.material) ? mesh.material : [mesh.material]) {
      materials.add(material.uuid);
      materialNames.push(material.name.length > 0 ? material.name : t("asset-material-unnamed"));
    }
    meshes.push({
      name: mesh.name.length > 0 ? mesh.name : t("asset-mesh-unnamed"),
      vertexCount: vertices,
      triangleCount,
      skinned: (object as THREE.SkinnedMesh).isSkinnedMesh === true,
      materialNames,
    });
    vertexCount += vertices;
  });
  return { meshes, materialCount: materials.size, vertexCount };
}

function parentBoneOf(object: THREE.Object3D): THREE.Bone | null {
  let parent = object.parent;
  while (parent !== null) {
    if ((parent as THREE.Bone).isBone === true) return parent as THREE.Bone;
    parent = parent.parent;
  }
  return null;
}

function boneDepth(object: THREE.Object3D): number {
  let depth = 0;
  let parent = object.parent;
  while (parent !== null) {
    if ((parent as THREE.Bone).isBone === true) depth += 1;
    parent = parent.parent;
  }
  return depth;
}

/** Flatten the skeleton in traversal order. */
function collectBoneInfo(root: THREE.Object3D): BoneInfo[] {
  const bones: BoneInfo[] = [];
  root.traverse((object) => {
    if ((object as THREE.Bone).isBone !== true) return;
    bones.push({
      name: object.name.length > 0 ? object.name : "bone-" + bones.length,
      parentName: parentBoneOf(object)?.name ?? null,
      index: bones.length,
      depth: boneDepth(object),
    });
  });
  return bones;
}

function toClipInfos(clips: readonly THREE.AnimationClip[]): ClipInfo[] {
  return clips.map((clip, index) => ({
    name: clip.name.length > 0 ? clip.name : t("asset-clip-unnamed", { index: index + 1 }),
    duration: Number.isFinite(clip.duration) && clip.duration > 0 ? clip.duration : 0,
    trackCount: clip.tracks.length,
  }));
}

function assetBaseName(fileName: string): string {
  const dot = fileName.lastIndexOf(".");
  return dot <= 0 ? fileName : fileName.slice(0, dot);
}

/** Everything one parsed scene needs to become a LoadedAsset. */
interface AssembleInput {
  request: LoadRequest;
  primary: File;
  format: AssetFormat;
  primaryBytes: ArrayBuffer;
  /** Parsed scene, before normalization. */
  scene: THREE.Object3D;
  clips: THREE.AnimationClip[];
  declaredUpAxis: UpAxis | null;
  declaredUnitScale: number | null;
  loaderRotatedZUp: boolean;
  dependencies: FingerprintDependency[];
  extraFileNames: string[];
  warnings: string[];
  reporter: Reporter;
  signal?: AbortSignal;
}

/** User overrides win only when they differ from the defaults; otherwise detection decides. */
function resolveAppliedUpAxis(requested: UpAxis, detected: UpAxis): UpAxis {
  return requested === "Z" ? "Z" : detected;
}

function resolveAppliedUnitScale(requested: number, detected: number): number {
  if (Number.isFinite(requested) && requested > 0 && Math.abs(requested - 1) > 1e-9) return requested;
  return detected;
}

/** Normalize, measure, fingerprint, and describe one parsed scene. */
async function assembleAsset(input: AssembleInput): Promise<ImportOutcome> {
  throwIfAborted(input.signal);
  input.reporter("preparing", input.primary.name, PHASE.preparing);
  const detectorInput = {
    format: input.format,
    scene: input.scene,
    declaredUpAxis: input.declaredUpAxis,
    declaredUnitScale: input.declaredUnitScale,
    loaderRotatedZUp: input.loaderRotatedZUp,
  };
  const detection = detectUnitAndAxis(detectorInput);
  const appliedUpAxis = resolveAppliedUpAxis(input.request.upAxis, detection.sourceUpAxis);
  const appliedUnitScale = resolveAppliedUnitScale(input.request.unitScale, detection.detectedUnitScale);
  let normalized: NormalizedScene | null = null;
  try {
    normalized = normalizeScene(input.scene, { sourceUpAxis: appliedUpAxis, unitScale: appliedUnitScale });
    const meshInfo = collectMeshInfo(normalized.root);
    const boneInfo = collectBoneInfo(normalized.root);
    if (meshInfo.meshes.length === 0 && boneInfo.length === 0) {
      throw new ImportFailure(importError("empty-scene", t("asset-error-empty-scene"), { retryable: false }));
    }
    const clipInfo = toClipInfos(input.clips);
    throwIfAborted(input.signal);
    const fingerprint = await computeAssetFingerprint({
      primaryBytes: input.primaryBytes,
      dependencies: input.dependencies,
      boneNames: boneInfo.map((bone) => bone.name),
      clips: clipInfo,
    });
    const rootNodeName = input.scene.name.length > 0 ? input.scene.name : assetBaseName(input.primary.name);
    const meta: AssetMeta = {
      name: input.primary.name,
      format: input.format,
      fileSize: input.primary.size,
      fingerprint,
      sourceUpAxis: appliedUpAxis,
      detectedUnitScale: detection.detectedUnitScale,
      appliedUnitScale,
      meshCount: meshInfo.meshes.length,
      materialCount: meshInfo.materialCount,
      boneCount: boneInfo.length,
      vertexCount: meshInfo.vertexCount,
      clips: clipInfo,
      bones: boneInfo,
      meshes: meshInfo.meshes,
      rootNodeName,
      loadedAt: new Date().toISOString(),
      extraFiles: input.extraFileNames,
    };
    if (detection.unitSource === "dimension-heuristic") {
      input.warnings.push(t("asset-warning-unit-inferred", { scale: detection.detectedUnitScale }));
    }
    if (detection.axisSource === "dimension-heuristic") {
      input.warnings.push(t("asset-warning-up-axis-inferred", { axis: detection.sourceUpAxis }));
    }
    const asset: LoadedAsset = { meta, root: normalized.root, clips: input.clips, bounds: normalized.bounds };
    input.reporter("done", input.primary.name, PHASE.done);
    return { ok: true, asset, warnings: input.warnings };
  } catch (error) {
    if (normalized !== null) disposeObject3D(normalized.root);
    throw error;
  }
}

/** Create the manager that resolves every loader URL inside the virtual file set. */
function createLoadingManager(
  vfs: VirtualFileMap,
  primaryPath: string,
  urls: Map<File, string>,
  resolvedFiles: Set<File>,
  unresolved: Set<string>,
  reporter: Reporter,
  primaryName: string,
): THREE.LoadingManager {
  const manager = new THREE.LoadingManager();
  manager.setURLModifier(createUrlModifier(vfs, primaryPath, urls, resolvedFiles, unresolved));
  manager.onProgress = (_url, itemsLoaded, itemsTotal) => {
    const fraction = itemsTotal > 0 ? itemsLoaded / itemsTotal : 1;
    reporter("parsing", primaryName, PHASE.parsingStart + (PHASE.parsingEnd - PHASE.parsingStart) * fraction);
  };
  return manager;
}

function gltfErrorMessage(event: ErrorEvent): string {
  return event.message.length > 0 ? event.message : t("asset-error-gltf-parse");
}

/** Parse one glTF/GLB document and return its scene and clips. */
/** Parse one glTF/GLB document. A .gltf file is passed as its JSON text, a GLB as bytes. */
async function parseGltf(
  data: ArrayBuffer | string,
  manager: THREE.LoadingManager,
): Promise<{ scene: THREE.Object3D; clips: THREE.AnimationClip[] }> {
  const loader = new GLTFLoader(manager);
  loader.setMeshoptDecoder(MeshoptDecoder);
  const gltf = await new Promise<GLTF>((resolve, reject) => {
    loader.parse(data, "", resolve, (event) => reject(new Error(gltfErrorMessage(event))));
  });
  return { scene: gltf.scene, clips: gltf.animations };
}

/** Parse one FBX file. External textures go through the loading manager. */
function parseFbx(primaryBytes: ArrayBuffer, manager: THREE.LoadingManager): { scene: THREE.Object3D; clips: THREE.AnimationClip[] } {
  const loader = new FBXLoader(manager);
  const scene = loader.parse(primaryBytes, "");
  return { scene, clips: scene.animations };
}

/** Turn a raw loader message into a structured import error. */
function classifyParseError(message: string): ImportError {
  const detail = message.length > 600 ? message.slice(0, 600) + "…" : message;
  if (/draco|basisu|ktx2/i.test(message)) {
    return importError("unsupported-compression", t("asset-error-unsupported-compression"), { retryable: false, detail });
  }
  if (/Failed to load buffer|Failed to load texture|Couldn.t load texture|fetch|network|(?:blob|data):/i.test(message)) {
    return importError("missing-dependencies", t("asset-error-missing-dependencies"), { retryable: true, detail });
  }
  if (/version|Unknown format|not supported|JSON|Unexpected token|parse|invalid|corrupt/i.test(message)) {
    return importError("parse-failed", t("asset-error-parse-failed"), { retryable: false, detail });
  }
  return importError("parse-failed", t("asset-error-parse-failed-short"), { retryable: false, detail });
}

/** Import pipeline shared by every container. */
async function runImport(request: LoadRequest): Promise<ImportOutcome> {
  throwIfAborted(request.signal);
  const files = request.files.filter((file) => file.size > 0);
  if (files.length === 0) {
    return fail(importError("no-files", t("asset-error-no-files"), { retryable: false }));
  }
  const selection = selectPrimaryFile(files);
  if (selection === null) {
    return fail(importError(
      "unsupported-format",
      t("asset-error-unsupported-format"),
      { retryable: false, detail: files.map((file) => file.name).join(t("asset-list-separator")) },
    ));
  }
  const warnings = [...selection.warnings];
  const vfs = createVirtualFileMap(files);
  const reporter = createReporter(request, Math.max(1, vfs.totalBytes));
  const primary = selection.file;
  const primaryPath = pathOfFile(vfs, primary);
  reporter("reading", primary.name, 0);
  const primaryBytes = await readFileBytes(primary, (loaded) => {
    reporter("reading", primary.name, (PHASE.readingEnd * loaded) / Math.max(1, primary.size));
  });
  throwIfAborted(request.signal);
  reporter("reading", primary.name, PHASE.readingEnd);

  if (selection.format === "glb" || selection.format === "gltf") {
    const document = asGltfDocument(selection.format === "glb" ? readGlbJson(primaryBytes) : readGltfJson(primaryBytes));
    const unsupported = findUnsupportedCompression(document);
    if (unsupported.length > 0) return fail(unsupportedCompressionError(unsupported));
    const preflight = preflightGltfDependencies(document, vfs, primaryPath, primary.name);
    if (preflight.missing.length > 0) {
      return fail(importError(
        "missing-dependencies",
        t("asset-error-missing-count", { count: preflight.missing.length }),
        { retryable: true, missing: preflight.missing, detail: describeMissingDependencies(preflight.missing) },
      ));
    }
    const urls = await createDependencyUrls(files, primary);
    const resolvedFiles = new Set<File>();
    const unresolved = new Set<string>();
    try {
      throwIfAborted(request.signal);
      reporter("parsing", primary.name, PHASE.parsingStart);
      const manager = createLoadingManager(vfs, primaryPath, urls.urls, resolvedFiles, unresolved, reporter, primary.name);
      const parsed = await parseGltf(selection.format === "gltf" ? decodeGltfText(primaryBytes) : primaryBytes, manager);
      const dependencies = [...preflight.dependencyFiles, ...resolvedFiles]
        .filter((file, index, list) => list.indexOf(file) === index)
        .map((file) => ({ name: pathOfFile(vfs, file), size: file.size }));
      return await assembleAsset({
        request,
        primary,
        format: selection.format,
        primaryBytes,
        scene: parsed.scene,
        clips: parsed.clips,
        declaredUpAxis: null,
        declaredUnitScale: null,
        loaderRotatedZUp: false,
        dependencies,
        extraFileNames: dependencies.map((dependency) => dependency.name),
        warnings,
        reporter,
        signal: request.signal,
      });
    } finally {
      urls.revoke();
    }
  }

  const declarations = readFbxDeclarations(primaryBytes);
  const urls = await createDependencyUrls(files, primary);
  const resolvedFiles = new Set<File>();
  const unresolved = new Set<string>();
  try {
    throwIfAborted(request.signal);
    reporter("parsing", primary.name, PHASE.parsingStart);
    const manager = createLoadingManager(vfs, primaryPath, urls.urls, resolvedFiles, unresolved, reporter, primary.name);
    const parsed = parseFbx(primaryBytes, manager);
    if (unresolved.size > 0) {
      warnings.push(t("asset-warning-fbx-textures-missing", {
        count: unresolved.size,
        names: [...unresolved].slice(0, 5).join(t("asset-list-separator")),
        suffix: unresolved.size > 5 ? t("asset-missing-more-suffix", { count: unresolved.size }) : "",
      }));
    }
    const loaderRotatedZUp = loaderRotatedToYUp(parsed.scene);
    if (loaderRotatedZUp) parsed.scene.rotation.set(0, 0, 0);
    const dependencies = [...resolvedFiles].map((file) => ({ name: pathOfFile(vfs, file), size: file.size }));
    return await assembleAsset({
      request,
      primary,
      format: "fbx",
      primaryBytes,
      scene: parsed.scene,
      clips: parsed.clips,
      declaredUpAxis: declarations.upAxis,
      declaredUnitScale: declarations.unitScale,
      loaderRotatedZUp,
      dependencies,
      extraFileNames: dependencies.map((dependency) => dependency.name),
      warnings,
      reporter,
      signal: request.signal,
    });
  } finally {
    urls.revoke();
  }
}

/**
 * Load FBX, glTF, or GLB files into a normalized Three.js scene.
 *
 * The selected files form a virtual file system; nothing is uploaded and no network request is
 * issued. A failure keeps the previously committed asset; a missing-dependency failure is
 * retryable and lists the exact files the retry needs.
 */
export async function loadAssetFiles(request: LoadRequest): Promise<ImportOutcome> {
  try {
    return await runImport(request);
  } catch (error) {
    if (error instanceof AbortedFailure || request.signal?.aborted === true) {
      return fail(importError("internal", t("asset-error-cancelled"), { retryable: true }));
    }
    if (error instanceof ImportFailure) return fail(error.error);
    const message = error instanceof Error ? error.message : String(error);
    return fail(classifyParseError(message));
  }
}

/** Exposed for the asset tests; production code goes through `loadAssetFiles`. */
export const assetLoaderInternals = {
  readGlbJson,
  readGltfJson,
  readFbxDeclarations,
  loaderRotatedToYUp,
  classifyParseError,
  resolveAppliedUpAxis,
  resolveAppliedUnitScale,
} as const;

/** Keep the bounds helper reachable for verification scripts. */
export { measureBox, toBounds };
