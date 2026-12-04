import type { Vec3 } from "./common";

/** Supported asset containers. */
export type AssetFormat = "glb" | "gltf" | "fbx";

/** Axis convention selection. The studio renders Z-up (+X forward, +Y right, +Z up). */
export type UpAxis = "Y" | "Z";

/** A file handed to the importer. */
export interface AssetFile {
  name: string;
  size: number;
  /** Original relative path inside a dropped folder, if any. */
  relativePath?: string;
  lastModified: number;
}

/** A file that a multi-file glTF import needs but did not receive. */
export interface MissingDependency {
  /** Name as referenced by the parent file. */
  name: string;
  /** Which file referenced it. */
  referencedBy: string;
  /** Where the reference came from: buffer, image, or unknown. */
  kind: "buffer" | "image" | "unknown";
}

/** One animation clip in the asset. */
export interface ClipInfo {
  name: string;
  duration: number;
  trackCount: number;
  /** Demo pack that supplied the clip, when the clip comes from the demo bundle. */
  source?: string;
}

/** One bone in the skeleton, flattened in traversal order. */
export interface BoneInfo {
  name: string;
  parentName: string | null;
  /** Traversal index; the root bone of the skeleton is 0 when present. */
  index: number;
  depth: number;
}

/** One mesh in the asset. */
export interface MeshInfo {
  name: string;
  vertexCount: number;
  triangleCount: number;
  skinned: boolean;
  materialNames: string[];
}

/** Everything the studio knows about a loaded asset, without Three.js handles. */
export interface AssetMeta {
  name: string;
  format: AssetFormat;
  fileSize: number;
  /** Content hash of the primary file: `sha256:<hex>`. */
  fingerprint: string;
  /** Axis the file declares or that detection inferred. */
  sourceUpAxis: UpAxis;
  /** Unit scale the loader applied, in meters per source unit. */
  detectedUnitScale: number;
  /** Unit scale the user forced, in meters per source unit. */
  appliedUnitScale: number;
  meshCount: number;
  materialCount: number;
  boneCount: number;
  vertexCount: number;
  clips: ClipInfo[];
  bones: BoneInfo[];
  meshes: MeshInfo[];
  /** Root node name of the loaded scene. */
  rootNodeName: string;
  loadedAt: string;
  /** Dependency file names that made it into the import. */
  extraFiles: string[];
}

/** A supplemental animation pack merged onto the primary character. */
export interface AssetAssociation {
  id: string;
  /** Display name of the supplemental asset. */
  name: string;
  /** Clip source label, for example "UAL2". */
  source: string;
  /** Clips this pack contributed. Removing the pack removes these names. */
  clipNames: string[];
  fileSize: number;
}

/** Loader progress, reported per file and per phase. */
export interface LoadProgress {
  phase: "reading" | "parsing" | "preparing" | "done";
  /** File currently being processed. */
  file: string;
  /** Bytes loaded, when the loader reports them. */
  loadedBytes: number;
  totalBytes: number;
  /** 0..1 overall progress. */
  ratio: number;
}

/** Result of a successful import, as consumed by the runtime bridge. */
export interface LoadedAsset {
  meta: AssetMeta;
  /** Three.js scene root. Held outside React state; see core/runtime/assetRuntime.ts. */
  root: import("three").Object3D;
  clips: import("three").AnimationClip[];
  /** World-space bounding box of the normalized scene. */
  bounds: { min: Vec3; max: Vec3; size: Vec3; center: Vec3 };
}

/** Import outcome. Failure keeps the previous asset in place. */
export type ImportOutcome =
  | { ok: true; asset: LoadedAsset; warnings: string[] }
  | { ok: false; error: ImportError; previousAssetKept: boolean };

/** Structured import error. The UI renders `message` and offers `recovery`. */
export interface ImportError {
  code:
    | "unsupported-format"
    | "no-files"
    | "read-failed"
    | "parse-failed"
    | "missing-dependencies"
    | "empty-scene"
    | "unsupported-compression"
    | "webgl-unavailable"
    | "internal";
  message: string;
  detail?: string;
  missing?: MissingDependency[];
  /** True when adding the listed files and retrying can succeed. */
  retryable: boolean;
}
