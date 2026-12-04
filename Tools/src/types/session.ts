import type { BoneSlot } from "./rig";
import type { ClipRole } from "./common";
import type { ClipLoopMode } from "./analysis";
import type { AssetFormat, UpAxis } from "./asset";
import type {
  AnalysisSettings,
  DesignReferences,
  PlaybackSettings,
  PreviewSettings,
  TuningSettings,
} from "./settings";
import type { LocomotionProfile } from "./profile";

/** Schema tag of the studio session document. Never change it in place; bump the version. */
export const SESSION_SCHEMA = "locomotion-studio/2.0";

/** Asset identity stored in a session document. Binary assets are never embedded. */
export interface SessionAssetInfo {
  name: string;
  format: AssetFormat;
  fingerprint: string;
  fileSize: number;
  upAxis: UpAxis;
  unitScale: number;
  boneCount: number;
  clipCount: number;
}

/** Clip identity stored in a session document. */
export interface SessionClipInfo {
  name: string;
  duration: number;
  role: ClipRole;
}

/** Serialized bone mapping: slot to bone name. */
export type SessionRigMapping = Record<BoneSlot, string | null>;

/** Serialized sole estimate. */
export interface SessionSoleInfo {
  method: "skinned-vertices" | "bone-offset";
  offsetM: number;
  pointCount: number;
  note: string;
}

/** Analysis summary attached to a session document. */
export interface SessionAnalysisSummary {
  algorithmVersion: string;
  settingsHash: string;
  confidence: "high" | "medium" | "low";
  warnings: string[];
  metrics: Record<string, number | null>;
}

/** Units the document uses. Fixed: the studio only writes SI. */
export interface SessionUnits {
  length: "m";
  time: "s";
  mass: "kg";
  force: "N";
  impulse: "N*s";
}

/** Full session snapshot, before it is wrapped with the schema tag. */
export interface SessionSnapshot {
  appVersion: string;
  savedAt: string;
  asset: SessionAssetInfo | null;
  clip: SessionClipInfo | null;
  rig: {
    mapping: SessionRigMapping;
    sole: { left: SessionSoleInfo; right: SessionSoleInfo };
  };
  settings: AnalysisSettings;
  tuning: TuningSettings;
  preview: PreviewSettings;
  playback: PlaybackSettings;
  design: DesignReferences;
  profile: LocomotionProfile;
  /** Per-clip manual loop/one-shot corrections; absent in 1.3 documents. */
  clipLoopOverrides: Record<string, ClipLoopMode>;
  analysisSummary: SessionAnalysisSummary | null;
  units: SessionUnits;
}
