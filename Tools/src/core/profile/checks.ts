import type { ContactPart } from "../../types/profile";
import type { TuningSettings } from "../../types/settings";
import type {
  AnimationProfile,
  LoadCheckItem,
  LoadCheckReport,
  LocomotionProfile,
} from "../../types/profile";
import { isValidAnimationId, isValidProfileName, nowIso } from "../../lib/misc";
import { t } from "../../i18n";
import { LOAD_MARGIN, deriveProfile, impulseMagnitude, peakForceN, type DeriveInput } from "./derive";
import { shapeNetShare, validateShape } from "./shape";

/** Inputs of a load-check evaluation. */
export interface LoadCheckInput {
  profile: LocomotionProfile;
  tuning: TuningSettings;
  gravityMps2: number;
  /** Measured operating speed per animation id, when an analysis is available. */
  operatingSpeeds?: Record<string, number>;
}

/** Design limits the studio reports. They never block export or loading. */
export const LIMITS = {
  maxAnimations: 64,
  maxContactRows: 1024,
  maxExternals: 8,
  maxOnsetTicks: 65535,
  solePointMin: 1,
  solePointMax: 4,
} as const;

function num(value: number, digits = 3): string {
  return Number.isFinite(value) ? value.toFixed(digits) : "N/A";
}

function finite(...values: number[]): boolean {
  return values.every((value) => Number.isFinite(value));
}

function item(
  id: string,
  severity: LoadCheckItem["severity"],
  scope: LoadCheckItem["scope"],
  title: string,
  message: string,
  detail?: Record<string, number>,
): LoadCheckItem {
  return detail === undefined
    ? { id, severity, scope, title, message }
    : { id, severity, scope, title, message, detail };
}

/** A title/message pair, both resolved in the active locale. */
function texts(slug: string, params?: Record<string, string | number>): { title: string; message: string } {
  return {
    title: t("check-" + slug + "-title"),
    message: params === undefined ? t("check-" + slug + "-message") : t("check-" + slug + "-message", params),
  };
}

function partLabel(part: ContactPart): string {
  return part === "left" ? t("profile-foot-left") : t("profile-foot-right");
}

function scopeFor(animation: AnimationProfile): { kind: "animation"; animationId: string } {
  return { kind: "animation", animationId: animation.id };
}

/** Animation identity, duplicates, and contact-row count. */
function checkAnimationShape(profile: LocomotionProfile): LoadCheckItem[] {
  const items: LoadCheckItem[] = [];
  if (profile.animations.length === 0) {
    const text = texts("profile-empty");
    items.push(item("profile.empty", "error", { kind: "profile" }, text.title, text.message));
    return items;
  }
  if (profile.animations.length > LIMITS.maxAnimations) {
    const text = texts("profile-animation-count", { count: profile.animations.length, limit: LIMITS.maxAnimations });
    items.push(item("profile.animationCount", "error", { kind: "profile" }, text.title, text.message));
  }
  const seen = new Set<string>();
  let rows = 0;
  for (const animation of profile.animations) {
    const scope = scopeFor(animation);
    rows += animation.contacts.length;
    if (!isValidAnimationId(animation.animId)) {
      const text = texts("animation-id", { id: animation.animId });
      items.push(item("animation.id", "error", scope, text.title, text.message));
    }
    const key = animation.animId.toLowerCase();
    if (seen.has(key)) {
      const text = texts("animation-duplicate", { id: animation.animId });
      items.push(item("animation.duplicate", "error", scope, text.title, text.message));
    }
    seen.add(key);
  }
  if (rows > LIMITS.maxContactRows) {
    const text = texts("profile-contact-count", { count: rows, limit: LIMITS.maxContactRows });
    items.push(item("profile.contactCount", "error", { kind: "profile" }, text.title, text.message));
  }
  return items;
}

/** Character block domains. */
function checkCharacter(input: LoadCheckInput): LoadCheckItem[] {
  const items: LoadCheckItem[] = [];
  const character = input.profile.character;
  const scope = { kind: "profile" as const };
  if (!finite(character.mass) || character.mass <= 0) {
    const text = texts("character-mass", { value: num(character.mass) });
    items.push(item("character.mass", "error", scope, text.title, text.message));
  }
  if (!finite(character.turnAccel) || character.turnAccel <= 0) {
    const text = texts("character-lat-accel", { value: num(character.turnAccel) });
    items.push(item("character.latAccel", "error", scope, text.title, text.message));
  }
  if (!finite(character.pivotRate) || character.pivotRate < 0) {
    const text = texts("character-pivot", { value: num(character.pivotRate) });
    items.push(item("character.pivot", "error", scope, text.title, text.message));
  }
  if (!finite(character.maxForceLeft) || character.maxForceLeft < 0) {
    const text = texts("character-strength", { value: num(character.maxForceLeft) });
    items.push(item("character.maxForceLeft", "error", scope, text.title, text.message));
  }
  if (!finite(character.maxForceRight) || character.maxForceRight < 0) {
    const text = texts("character-strength", { value: num(character.maxForceRight) });
    items.push(item("character.maxForceRight", "error", scope, text.title, text.message));
  }
  if (!finite(character.forceRiseLeft) || character.forceRiseLeft < 0) {
    const text = texts("character-rise-time", { value: num(character.forceRiseLeft) });
    items.push(item("character.forceRiseLeft", "error", scope, text.title, text.message));
  }
  if (!finite(character.forceRiseRight) || character.forceRiseRight < 0) {
    const text = texts("character-rise-time", { value: num(character.forceRiseRight) });
    items.push(item("character.forceRiseRight", "error", scope, text.title, text.message));
  }
  if (!finite(character.peakPowerLeft) || character.peakPowerLeft < 0) {
    const text = texts("character-leg-power", { value: num(character.peakPowerLeft) });
    items.push(item("character.peakPowerLeft", "error", scope, text.title, text.message));
  }
  if (!finite(character.peakPowerRight) || character.peakPowerRight < 0) {
    const text = texts("character-leg-power", { value: num(character.peakPowerRight) });
    items.push(item("character.peakPowerRight", "error", scope, text.title, text.message));
  }
  return items;
}

/** Binding domains per animation. */
function checkBinding(animation: AnimationProfile, tuning: TuningSettings): LoadCheckItem[] {
  const items: LoadCheckItem[] = [];
  const scope = scopeFor(animation);
  const { patternRegime, strideM, cadenceMaxHz, stanceWindowS, solePointCount } = animation.binding;
  if (patternRegime.trim().length === 0) {
    const text = texts("binding-pattern", { anim: animation.animId });
    items.push(item("binding.pattern", "error", scope, text.title, text.message));
  }
  if (!finite(strideM) || strideM <= 0) {
    const text = texts("binding-stride", { value: num(strideM) });
    items.push(item("binding.stride", "error", scope, text.title, text.message));
  }
  if (!finite(cadenceMaxHz) || cadenceMaxHz <= 0) {
    const text = texts("binding-cadence", { value: num(cadenceMaxHz) });
    items.push(item("binding.cadence", "error", scope, text.title, text.message));
  }
  if (!finite(stanceWindowS) || stanceWindowS <= 0) {
    const text = texts("binding-stance", { value: num(stanceWindowS) });
    items.push(item("binding.stance", "error", scope, text.title, text.message));
  }
  if (!Number.isInteger(solePointCount) || solePointCount < LIMITS.solePointMin || solePointCount > LIMITS.solePointMax) {
    const text = texts("binding-sole-points", { min: LIMITS.solePointMin, max: LIMITS.solePointMax, value: num(solePointCount, 0) });
    items.push(item("binding.solePoints", "error", scope, text.title, text.message));
  }
  const stanceTicks = Math.round(stanceWindowS * tuning.tickRateHz);
  if (Number.isFinite(stanceTicks) && stanceTicks <= 0) {
    const text = texts("binding-stance-ticks", { window: num(stanceWindowS), rate: num(tuning.tickRateHz, 0) });
    items.push(item("binding.stanceTicks", "error", scope, text.title, text.message));
  }
  return items;
}

/** Per-contact drive checks, including the joint profile/binding rules. */
function checkContacts(input: LoadCheckInput, animation: AnimationProfile): LoadCheckItem[] {
  const items: LoadCheckItem[] = [];
  const { profile, tuning, gravityMps2 } = input;
  const character = profile.character;
  const cap = animation.binding.strideM * animation.binding.cadenceMaxHz;
  const seen = new Set<string>();

  for (const contact of animation.contacts) {
    const scope = { kind: "contact" as const, animationId: animation.id, contactId: contact.id };
    const label = t("check-contact-label", {
      anim: animation.animId,
      foot: partLabel(contact.part),
      index: contact.contactIndex,
    });
    const key = contact.part + ":" + contact.contactIndex;
    if (!Number.isInteger(contact.contactIndex) || contact.contactIndex < 0) {
      const text = texts("contact-index", { label });
      items.push(item("contact.index", "error", scope, text.title, text.message));
    }
    if (!animation.binding.contactIndices[contact.part]?.includes(contact.contactIndex)) {
      const text = texts("contact-index-missing", { label });
      items.push(item("contact.indexMissing", "error", scope, text.title, text.message));
    }
    if (seen.has(key)) {
      const text = texts("contact-duplicate", { label });
      items.push(item("contact.duplicate", "error", scope, text.title, text.message));
    }
    seen.add(key);
    const shapeError = validateShape(contact.shape);
    if (shapeError !== null) {
      const text = texts("contact-shape", { label, error: shapeError });
      items.push(item("contact.shape", "error", scope, text.title, text.message));
    }
    if (!finite(contact.onset) || contact.onset < 0) {
      const text = texts("contact-onset", { label, value: num(contact.onset) });
      items.push(item("contact.onset", "error", scope, text.title, text.message));
    }
    if (!finite(...contact.impulse)) {
      const text = texts("contact-impulse-finite", { label });
      items.push(item("contact.impulseFinite", "error", scope, text.title, text.message));
    }
    if (Number.isFinite(contact.impulse[2]) && Math.abs(contact.impulse[2]) > 1e-9) {
      const text = texts("contact-up-reserved", { label });
      items.push(item("contact.upReserved", "error", scope, text.title, text.message));
    }
    const frictionOk = finite(contact.friction) && contact.friction > 0;
    if (!frictionOk) {
      const text = texts("contact-friction", { label, value: num(contact.friction, 2) });
      items.push(item("contact.friction", "error", scope, text.title, text.message));
    }
    if (!finite(animation.binding.stanceWindowS) || !finite(contact.onset)) continue;

    if (contact.onset >= animation.binding.stanceWindowS) {
      const text = texts("contact-onset-vs-stance", {
        label,
        onset: num(contact.onset),
        stance: num(animation.binding.stanceWindowS),
      });
      items.push(item(
        "contact.onsetVsStance",
        "error",
        scope,
        text.title,
        text.message,
        { onset: contact.onset, stanceWindowS: animation.binding.stanceWindowS },
      ));
      continue;
    }

    const peakN = peakForceN(animation, contact, tuning.tickRateHz);
    if (peakN !== null && Number.isFinite(peakN) && frictionOk) {
      const nominalRequired = peakN / (LOAD_MARGIN * character.mass * gravityMps2);
      // A generated row stores the contract value computed against the actual plant load at each
      // tick. A hand-edited row has no such load history, so the nominal single-support bound is
      // the conservative fallback.
      const storedRequired = contact.requiredFriction;
      const requiredFriction =
        animation.autoGenerated === true && storedRequired !== undefined && Number.isFinite(storedRequired)
          ? storedRequired
          : Math.max(storedRequired ?? 0, nominalRequired);
      if (contact.friction < requiredFriction - 1e-9) {
        const text = texts("friction-below-minimum", {
          label,
          friction: num(contact.friction, 2),
          required: num(requiredFriction, 2),
        });
        items.push(item(
          "friction.belowMinimum",
          "warning",
          scope,
          text.title,
          text.message,
          { declaredFriction: contact.friction, requiredFriction, peakForceN: peakN },
        ));
      }
    }

    const operating = input.operatingSpeeds?.[animation.id];
    if (operating !== undefined && Number.isFinite(operating) && operating > 0 && animation.loopMode === "loop" && Number.isFinite(cap) && cap > 0) {
      if (operating > cap) {
        const text = texts("cadence-speed-cap", { label, speed: num(operating), cap: num(cap) });
        items.push(item("cadence.speedCap", "error", scope, text.title, text.message, { operatingSpeedMps: operating, capMps: cap }));
      }
    }

    const onsetTicks = Math.ceil(contact.onset * tuning.tickRateHz);
    if (Number.isFinite(onsetTicks) && onsetTicks > LIMITS.maxOnsetTicks) {
      const text = texts("tick-onset-overflow", {
        label,
        onset: num(contact.onset),
        ticks: onsetTicks,
        rate: num(tuning.tickRateHz, 0),
      });
      items.push(item("tick.onsetOverflow", "error", scope, text.title, text.message));
    }
  }
  // The generator closes a loop in its row solve; a residual there is part of the signed-lobe
  // result, not a hand-authored drift. Only a manually edited row set is checked for closure.
  if (animation.loopMode === "loop" && animation.autoGenerated !== true && animation.contacts.length > 0) {
    let netX = 0;
    let netY = 0;
    let total = 0;
    for (const contact of animation.contacts) {
      const forward = impulseMagnitude(contact.impulse);
      if (!(forward > 0)) continue;
      const net = forward * shapeNetShare(contact.shape);
      netX += (contact.impulse[0] / forward) * net;
      netY += (contact.impulse[1] / forward) * net;
      total += forward;
    }
    const net = Math.hypot(netX, netY);
    if (net > Math.max(0.5, total * 0.01)) {
      const text = texts("cycle-net-impulse", { anim: animation.animId, net: num(net, 1) });
      items.push(item(
        "cycle.netImpulse",
        "warning",
        scopeFor(animation),
        text.title,
        text.message,
        { netImpulseNs: net, totalImpulseNs: total },
      ));
    }
  }
  return items;
}

/** Information rows that are useful but never block an export. */
function checkInfo(animation: AnimationProfile): LoadCheckItem[] {
  const scope = scopeFor(animation);
  if (animation.contacts.length === 0) {
    const text = texts("animation-no-contacts", { anim: animation.animId });
    return [item("animation.noContacts", "info", scope, text.title, text.message)];
  }
  return [];
}

/** External force program checks. These are independent of animations and the binding. */
function checkExternals(profile: LocomotionProfile): LoadCheckItem[] {
  const items: LoadCheckItem[] = [];
  if (profile.externals.length > LIMITS.maxExternals) {
    const text = texts("external-count", { count: profile.externals.length, limit: LIMITS.maxExternals });
    items.push(item("external.count", "error", { kind: "profile" }, text.title, text.message));
  }
  const seen = new Set<string>();
  for (const preset of profile.externals) {
    const scope = { kind: "external" as const, externalId: preset.id };
    if (!isValidProfileName(preset.name)) {
      const text = texts("external-name", { name: preset.name });
      items.push(item("external.name", "error", scope, text.title, text.message));
    }
    if (seen.has(preset.name)) {
      const text = texts("external-duplicate", { name: preset.name });
      items.push(item("external.duplicate", "error", scope, text.title, text.message));
    }
    seen.add(preset.name);
    if (!finite(...preset.impulse) || !finite(...preset.offset)) {
      const text = texts("external-finite");
      items.push(item("external.finite", "error", scope, text.title, text.message));
    }
    if (!finite(preset.onset) || preset.onset < 0) {
      const text = texts("external-onset", { value: num(preset.onset) });
      items.push(item("external.onset", "error", scope, text.title, text.message));
    }
    if (!finite(preset.duration) || preset.duration < 0) {
      const text = texts("external-duration", { value: num(preset.duration) });
      items.push(item("external.duration", "error", scope, text.title, text.message));
    }
    const shapeError = validateShape(preset.shape, true);
    if (shapeError !== null) {
      const text = texts("external-shape", { error: shapeError });
      items.push(item("external.shape", "error", scope, text.title, text.message));
    }
  }
  return items;
}

/** Evaluate every CBL load check. */
export function evaluateLoadChecks(input: LoadCheckInput): LoadCheckReport {
  const items: LoadCheckItem[] = [
    ...checkAnimationShape(input.profile),
    ...checkCharacter(input),
    ...checkExternals(input.profile),
  ];

  for (const animation of input.profile.animations) {
    items.push(...checkBinding(animation, input.tuning));
    items.push(...checkContacts(input, animation));
    items.push(...checkInfo(animation));
  }

  const deriveInput: DeriveInput = {
    profile: input.profile,
    tuning: input.tuning,
    gravityMps2: input.gravityMps2,
    operatingSpeeds: input.operatingSpeeds,
  };

  const errors = items.filter((entry) => entry.severity === "error");
  const warnings = items.filter((entry) => entry.severity === "warning");
  const infos = items.filter((entry) => entry.severity === "info");

  return {
    passed: errors.length === 0,
    errors,
    warnings,
    infos,
    derived: deriveProfile(deriveInput),
    checkedAt: nowIso(),
  };
}

/** All check items that apply to one animation. */
export function itemsForAnimation(report: LoadCheckReport, animationId: string): LoadCheckItem[] {
  const all = [...report.errors, ...report.warnings, ...report.infos];
  return all.filter((entry) => "animationId" in entry.scope && entry.scope.animationId === animationId);
}
