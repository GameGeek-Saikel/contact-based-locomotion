import type { BoneSlot } from "../../types/rig";
import type { BoneCatalog } from "../../types/rig";
import type { BoneMatch, RigMapping } from "../../types/rig";
import { t } from "../../i18n";

/**
 * Names are matched after a light normalization: lower case, without the common rig prefixes
 * and without separators. `mixamorig:LeftFoot`, `LeftFoot`, and `left_foot` all normalize
 * the same way.
 */
export function normalizeBoneName(name: string): string {
  return name
    .toLowerCase()
    .replace(/^mixamorig[:_\s-]*/, "")
    .replace(/^bip0?1[_:\s-]*/, "")
    .replace(/^armature[|/]/g, "")
    .replace(/[\s_.:|/-]/g, "");
}

/** Alias table in match priority order. Each alias is already normalized. */
const ALIASES: Record<BoneSlot, readonly string[]> = {
  root: ["root", "rootbone", "rootnode", "reference", "armature", "origin"],
  hips: ["hips", "hip", "pelvis", "pelvisroot", "cog", "centerofmass", "hipjoint"],
  leftFoot: [
    "leftfoot",
    "footleft",
    "footl",
    "lfoot",
    "leftankle",
    "ankleleft",
    "anklel",
    "lankle",
    "leftfootbone",
  ],
  rightFoot: [
    "rightfoot",
    "footright",
    "footr",
    "rfoot",
    "rightankle",
    "ankleright",
    "ankler",
    "rankle",
    "rightfootbone",
  ],
  leftToe: [
    "lefttoebase",
    "toebaseleft",
    "lefttoe",
    "toeleft",
    "toel",
    "ltoe",
    "leftball",
    "ballleft",
    "balll",
    "lball",
    "lefttoetip",
  ],
  rightToe: [
    "righttoebase",
    "toebaseright",
    "righttoe",
    "toeright",
    "toer",
    "rtoe",
    "rightball",
    "ballright",
    "ballr",
    "rball",
    "righttoetip",
  ],
};

/** Suffix fragments that suggest a slot, used when no alias matches exactly. */
const SUFFIX_HINTS: Record<BoneSlot, readonly string[]> = {
  root: ["root"],
  hips: ["hips", "pelvis"],
  leftFoot: ["leftfoot", "footl"],
  rightFoot: ["rightfoot", "footr"],
  leftToe: ["lefttoe", "toel", "balll"],
  rightToe: ["righttoe", "toer", "ballr"],
};

function scoreName(slot: BoneSlot, normalized: string): number {
  const aliases = ALIASES[slot];
  const exact = aliases.indexOf(normalized);
  if (exact >= 0) return 100 - exact;
  for (const [index, alias] of aliases.entries()) {
    if (normalized.endsWith(alias)) return 70 - index;
    if (normalized.startsWith(alias)) return 60 - index;
  }
  for (const hint of SUFFIX_HINTS[slot]) {
    if (normalized.includes(hint)) return 40;
  }
  return 0;
}

/** Slots the analyzer needs and their order. */
const SLOT_ORDER: readonly BoneSlot[] = [
  "root",
  "hips",
  "leftFoot",
  "rightFoot",
  "leftToe",
  "rightToe",
];

/** Only bones that look like legs or the body core are considered for the leg slots. */
const EXCLUDED_TOKENS = ["hand", "finger", "thumb", "index", "middle", "ring", "pinky", "arm", "shoulder", "clavicle", "neck", "head", "jaw"];

function isLegCandidate(normalized: string): boolean {
  return !EXCLUDED_TOKENS.some((token) => normalized.includes(token)) || normalized.includes("foot");
}

function matchFromCandidates(slot: BoneSlot, bones: BoneCatalog): BoneMatch {
  let best: { name: string; score: number } | null = null;
  const candidates: string[] = [];
  for (const bone of bones.bones) {
    const normalized = normalizeBoneName(bone.name);
    if (!isLegCandidate(normalized)) continue;
    const score = scoreName(slot, normalized);
    if (score <= 0) continue;
    candidates.push(bone.name);
    if (best === null || score > best.score) best = { name: bone.name, score };
  }
  candidates.sort();
  if (best === null) {
    return {
      bone: null,
      confidence: "low",
      source: "auto",
      reason: t("rig-automap-no-match"),
      candidates: candidates.slice(0, 6),
    };
  }
  const confidence = best.score >= 90 ? "high" : best.score >= 60 ? "medium" : "low";
  const reason =
    best.score >= 90
      ? t("rig-automap-exact-match")
      : best.score >= 60
        ? t("rig-automap-fragment-match")
        : t("rig-automap-weak-match");
  return { bone: best.name, confidence, source: "auto", reason, candidates: candidates.slice(0, 6) };
}

/**
 * In the UAL skeleton the hips bone is `pelvis`; a rig without a dedicated root bone can use
 * the topmost bone as the root. The fallback keeps confidence low so the designer checks it.
 */
function fallbackRoot(bones: BoneCatalog): string | null {
  for (const bone of bones.bones) {
    let current: import("three").Object3D | null = bone;
    let isTopmost = true;
    while (current !== null) {
      if (current !== bone && (current as unknown as { isBone?: boolean }).isBone === true) {
        isTopmost = false;
        break;
      }
      current = current.parent;
    }
    if (isTopmost) return bone.name;
  }
  return bones.bones[0]?.name ?? null;
}

/** Build an automatic mapping and the reasons behind it. */
export function autoMapRig(bones: BoneCatalog): RigMapping {
  const mapping = {} as RigMapping;
  const used = new Map<string, BoneSlot>();

  for (const slot of SLOT_ORDER) {
    const match = matchFromCandidates(slot, bones);
    if (match.bone !== null && used.has(match.bone)) {
      const owner = used.get(match.bone) as BoneSlot;
      mapping[slot] = {
        bone: null,
        confidence: "low",
        source: "auto",
        reason: t("rig-automap-duplicate", { bone: match.bone, owner }),
        candidates: match.candidates,
      };
      continue;
    }
    if (match.bone !== null) used.set(match.bone, slot);
    mapping[slot] = match;
  }

  if (mapping.root.bone === null) {
    const root = fallbackRoot(bones);
    if (root !== null) {
      mapping.root = {
        bone: root,
        confidence: "low",
        source: "auto",
        reason: t("rig-automap-root-fallback"),
        candidates: [root],
      };
    }
  }

  if (mapping.hips.bone === null && mapping.root.bone !== null) {
    mapping.hips = {
      bone: mapping.root.bone,
      confidence: "low",
      source: "auto",
      reason: t("rig-automap-hips-fallback"),
      candidates: [mapping.root.bone],
    };
  }

  return mapping;
}

/** Slots missing from a mapping, in slot order. */
export function missingSlots(mapping: RigMapping): BoneSlot[] {
  return SLOT_ORDER.filter((slot) => mapping[slot].bone === null);
}
