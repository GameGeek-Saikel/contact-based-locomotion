import type * as THREE from "three";
import type { ClipRole } from "../../types/common";
import type { AnalysisProgress, AnalysisResult } from "../../types/analysis";
import type { AnalysisSettings, TuningSettings } from "../../types/settings";
import type { SoleReport } from "../../types/rig";

/** Bone names the analysis resolves on its private clone. */
export interface AnalyzeBoneNames {
  root: string | null;
  hips: string | null;
  leftFoot: string | null;
  rightFoot: string | null;
  leftToe: string | null;
  rightToe: string | null;
}

/** Everything one analysis run needs. The runner builds it; the analyzer never reads the store. */
export interface AnalyzeInput {
  /** Live asset root. The analyzer clones it and never mutates this tree. */
  root: THREE.Object3D;
  clips: THREE.AnimationClip[];
  clipName: string;
  clipRole: ClipRole;
  /**
   * Weak binding/name hint from the asset metadata. It only tips the classifier; the sampled
   * motion decides. Null or omitted means no hint. Use {@link loopOverride} for a manual correction.
   */
  clipLoop?: boolean | null;
  /** Manual loop/one-shot correction for this clip; null or omitted means automatic. */
  loopOverride?: "loop" | "once" | null;
  boneNames: AnalyzeBoneNames;
  sole: SoleReport;
  settings: AnalysisSettings;
  tuning: TuningSettings;
  /** Character mass used for the force estimate, kg. */
  mass: number;
  /** Extra vertical contact offsets per foot, m. */
  contactOffsets: { left: number; right: number };
  /** Unit scale applied to the scene, meters per source unit. */
  unitScale: number;
  /** Source axis of the skeleton, used to pick its local forward axis for root yaw. */
  sourceUpAxis: "Y" | "Z";
  onProgress: (progress: AnalysisProgress) => void;
  signal: AbortSignal;
}

/** Analyzer entry point implemented by core/analysis/index.ts. */
export type AnalyzeClip = (input: AnalyzeInput) => Promise<AnalysisResult>;
