import type { Confidence, Foot } from "./common";
import { t } from "../i18n";

/** Bone the analysis needs. */
export type BoneSlot = "root" | "hips" | "leftFoot" | "rightFoot" | "leftToe" | "rightToe";

/** Bones in a stable order for tables. */
export const BONE_SLOTS: readonly BoneSlot[] = [
  "root",
  "hips",
  "leftFoot",
  "rightFoot",
  "leftToe",
  "rightToe",
];

/** Human label for a slot. Getter properties keep the active locale at render time. */
export const BONE_SLOT_LABEL: Record<BoneSlot, string> = {
  get root() {
    return t("bone-root");
  },
  get hips() {
    return t("bone-hips");
  },
  get leftFoot() {
    return t("bone-left-foot");
  },
  get rightFoot() {
    return t("bone-right-foot");
  },
  get leftToe() {
    return t("bone-left-toe");
  },
  get rightToe() {
    return t("bone-right-toe");
  },
};

/** Slots a full analysis needs; missing ones disable analysis with a named reason. */
export const REQUIRED_BONE_SLOTS: readonly BoneSlot[] = ["root", "leftFoot", "rightFoot"];
/** Slots that improve the analysis but are optional. */
export const OPTIONAL_BONE_SLOTS: readonly BoneSlot[] = ["hips", "leftToe", "rightToe"];

/** One resolved bone slot. */
export interface BoneMatch {
  /** Bone name, or null when unmapped. */
  bone: string | null;
  confidence: Confidence;
  source: "auto" | "manual" | "unmapped";
  /** Why this bone was chosen, shown in the rig tab. */
  reason: string;
  /** Runner-up names considered, for transparency. */
  candidates: string[];
}

/** Bone mapping for every slot. */
export type RigMapping = Record<BoneSlot, BoneMatch>;

/** How the sole contact point is derived for one foot. */
export type SoleMethod = "skinned-vertices" | "bone-offset";

/** Sole estimate for one foot. */
export interface FootSoleEstimate {
  method: SoleMethod;
  /** Vertical offset added to the fallback bone probes, meters. Skinned probes ignore it. */
  offsetM: number;
  /** Number of skinned vertices sampled, 0 for the bone-offset fallback. */
  pointCount: number;
  /** Reference bone the fallback uses: the foot or the toe. */
  referenceBone: string | null;
  /** Lowest sampled vertex height in bind pose, meters; null for the fallback. */
  bindLowestHeightM: number | null;
  /** Human readable note shown in the UI. */
  note: string;
}

/** Sole estimates for both feet. */
export type SoleReport = Record<Foot, FootSoleEstimate>;

/** Every bone, skeleton, and skinned mesh owned by one scene root. */
export interface BoneCatalog {
  bones: import("three").Bone[];
  /** First bone registered under each name; the analysis resolves mappings through this. */
  byName: Map<string, import("three").Bone>;
  skeletons: import("three").Skeleton[];
  skinnedMeshes: import("three").SkinnedMesh[];
}

/** Resolved bone objects for the current asset, cached by the analysis pipeline. */
export interface ResolvedRig {
  root: import("three").Object3D | null;
  hips: import("three").Object3D | null;
  feet: Record<Foot, import("three").Object3D | null>;
  toes: Record<Foot, import("three").Object3D | null>;
  /** All skeletons owned by the asset. */
  skeletons: import("three").Skeleton[];
  /** Meshes that carry skinning, used for sole vertices. */
  skinnedMeshes: import("three").SkinnedMesh[];
  /** Slots that are missing from the mapping. */
  missing: BoneSlot[];
}
