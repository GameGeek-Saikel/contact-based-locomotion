import type { ImportOutcome, LoadProgress, UpAxis } from "../../types/asset";

/** One import request. Files are read with the File API; nothing is uploaded. */
export interface LoadRequest {
  files: File[];
  /** Axis the model is rotated from. The loader normalizes to Z-up (+X forward, +Y right, +Z up). */
  upAxis: UpAxis;
  /** Multiplier applied after loading, meters per source unit. */
  unitScale: number;
  onProgress?: (progress: LoadProgress) => void;
  signal?: AbortSignal;
}

/** Loader entry point implemented by core/assets/loader.ts. */
export type LoadAssetFiles = (request: LoadRequest) => Promise<ImportOutcome>;
