import type { Foot } from "../../types/common";
import type {
  AnalysisSettings,
  DesignReferences,
  PreviewSettings,
  TuningSettings,
} from "../../types/settings";
import type { AnalysisResult } from "../../types/analysis";
import type { LocomotionProfile, AnimationDerived } from "../../types/profile";
import type { SoleReport } from "../../types/rig";
import { clamp, roundTo } from "../../lib/misc";
import { findParamSpec, type ParamSpec } from "./params";
import { t } from "../../i18n";

/** Context that selects a row inside a parameter table. */
export interface ParamContext {
  animationId?: string;
  contactId?: string;
  foot?: Foot;
  externalId?: string;
  /** Vector component for external presets. */
  component?: 0 | 1 | 2;
}

/** The mutable parts of the studio a parameter read or write can touch. */
export interface ParamAnimationView {
  profile: LocomotionProfile;
  preview: PreviewSettings;
  design: DesignReferences;
  sole: SoleReport;
}

/** Validate a candidate value against its spec. Returns a message, or null when valid. */
export function validateParamValue(spec: ParamSpec, value: number): string | null {
  if (!Number.isFinite(value)) return t("profile-param-error-finite");
  if (value < spec.min || value > spec.max) {
    return spec.unit.length > 0
      ? t("profile-param-error-range", { min: spec.min, max: spec.max, unit: spec.unit })
      : t("profile-param-error-range-no-unit", { min: spec.min, max: spec.max });
  }
  if (spec.integer === true && !Number.isInteger(value)) {
    return t("profile-param-error-integer");
  }
  return null;
}

/** Round a value to the spec precision and step. */
export function normalizeParamValue(spec: ParamSpec, value: number): number {
  const stepped = spec.step > 0 ? Math.round(value / spec.step) * spec.step : value;
  return roundTo(clamp(stepped, spec.min, spec.max), spec.precision);
}

/** Read the current value of a parameter. Returns null when the row has no value. */
export function readParam(view: ParamAnimationView, specId: string, context: ParamContext): number | null {
  const spec = findParamSpec(specId);
  if (spec === undefined) return null;
  const { profile, preview, design, sole } = view;
  const animation = context.animationId === undefined ? undefined : profile.animations.find((entry) => entry.id === context.animationId);
  const contact = animation === undefined || context.contactId === undefined
    ? undefined
    : animation.contacts.find((entry) => entry.id === context.contactId);
  const external = context.externalId === undefined
    ? undefined
    : profile.externals.find((entry) => entry.id === context.externalId);
  const component = (context.component ?? spec.component ?? 0) as 0 | 1 | 2;

  switch (specId) {
    case "character.mass":
      return profile.character.mass;
    case "character.turnAccel":
      return profile.character.turnAccel;
    case "character.pivotRate":
      return profile.character.pivotRate;
    case "character.maxForceLeft":
      return profile.character.maxForceLeft;
    case "character.maxForceRight":
      return profile.character.maxForceRight;
    case "character.forceRiseLeft":
      return profile.character.forceRiseLeft;
    case "character.forceRiseRight":
      return profile.character.forceRiseRight;
    case "character.peakPowerLeft":
      return profile.character.peakPowerLeft;
    case "character.peakPowerRight":
      return profile.character.peakPowerRight;
    case "contact.onset":
      return contact?.onset ?? null;
    case "contact.impulseForward":
      return contact?.impulse[0] ?? null;
    case "contact.impulseRight":
      return contact?.impulse[1] ?? null;
    case "contact.impulseUp":
      return contact?.impulse[2] ?? null;
    case "contact.friction":
      return contact?.friction ?? null;
    case "binding.strideM":
      return animation?.binding.strideM ?? null;
    case "binding.cadenceMaxHz":
      return animation?.binding.cadenceMaxHz ?? null;
    case "binding.stanceWindowS":
      return animation?.binding.stanceWindowS ?? null;
    case "binding.solePointCount":
      return animation?.binding.solePointCount ?? null;
    case "gait.maxFootLiftM":
      return design.gait.maxFootLiftM;
    case "gait.footClearanceM":
      return design.gait.footClearanceM;
    case "jump.heightM":
      return design.jump.heightM;
    case "jump.takeoffSpeedMps":
      return design.jump.takeoffSpeedMps;
    case "jump.airControl":
      return design.jump.airControl;
    case "jump.coyoteTimeS":
      return design.jump.coyoteTimeS;
    case "jump.jumpBufferS":
      return design.jump.jumpBufferS;
    case "foot.leftSoleOffsetM":
      return sole.left.offsetM;
    case "foot.rightSoleOffsetM":
      return sole.right.offsetM;
    case "foot.leftContactOffsetM":
      return design.foot.leftContactOffsetM;
    case "foot.rightContactOffsetM":
      return design.foot.rightContactOffsetM;
    case "preview.pelvisOffsetM":
      return preview.pelvisOffsetM;
    case "preview.rootMotionScale":
      return preview.rootMotionScale;
    case "preview.clipPlaybackScale":
      return preview.clipPlaybackScale;
    case "external.impulse":
      return external === undefined ? null : external.impulse[component];
    case "external.offset":
      return external === undefined ? null : external.offset[component];
    case "external.onset":
      return external?.onset ?? null;
    case "external.duration":
      return external?.duration ?? null;
    default:
      return null;
  }
}

/**
 * Write a normalized value into the view. Mutates the view in place; the caller owns the
 * immutable wrapper. Returns false when the row cannot accept a value.
 */
export function applyParam(view: ParamAnimationView, specId: string, context: ParamContext, value: number): boolean {
  const spec = findParamSpec(specId);
  if (spec === undefined) return false;
  const { profile, preview, design } = view;
  const animation = context.animationId === undefined ? undefined : profile.animations.find((entry) => entry.id === context.animationId);
  const contact = animation === undefined || context.contactId === undefined
    ? undefined
    : animation.contacts.find((entry) => entry.id === context.contactId);
  const external = context.externalId === undefined
    ? undefined
    : profile.externals.find((entry) => entry.id === context.externalId);
  const component = (context.component ?? spec.component ?? 0) as 0 | 1 | 2;

  switch (specId) {
    case "character.mass":
      profile.character.mass = value;
      return true;
    case "character.turnAccel":
      profile.character.turnAccel = value;
      return true;
    case "character.pivotRate":
      profile.character.pivotRate = value;
      return true;
    case "character.maxForceLeft":
      profile.character.maxForceLeft = value;
      return true;
    case "character.maxForceRight":
      profile.character.maxForceRight = value;
      return true;
    case "character.forceRiseLeft":
      profile.character.forceRiseLeft = value;
      return true;
    case "character.forceRiseRight":
      profile.character.forceRiseRight = value;
      return true;
    case "character.peakPowerLeft":
      profile.character.peakPowerLeft = value;
      return true;
    case "character.peakPowerRight":
      profile.character.peakPowerRight = value;
      return true;
    case "contact.onset":
      if (contact === undefined) return false;
      contact.onset = value;
      return true;
    case "contact.impulseForward":
      if (contact === undefined) return false;
      contact.impulse[0] = value;
      return true;
    case "contact.impulseRight":
      if (contact === undefined) return false;
      contact.impulse[1] = value;
      return true;
    case "contact.impulseUp":
      if (contact === undefined) return false;
      contact.impulse[2] = value;
      return true;
    case "contact.friction":
      if (contact === undefined) return false;
      contact.friction = value;
      return true;
    case "binding.strideM":
      if (animation === undefined) return false;
      animation.binding.strideM = value;
      return true;
    case "binding.cadenceMaxHz":
      if (animation === undefined) return false;
      animation.binding.cadenceMaxHz = value;
      return true;
    case "binding.stanceWindowS":
      if (animation === undefined) return false;
      animation.binding.stanceWindowS = value;
      return true;
    case "binding.solePointCount":
      if (animation === undefined) return false;
      animation.binding.solePointCount = Math.round(value);
      return true;
    case "gait.maxFootLiftM":
      design.gait.maxFootLiftM = value;
      return true;
    case "gait.footClearanceM":
      design.gait.footClearanceM = value;
      return true;
    case "jump.heightM":
      design.jump.heightM = value;
      return true;
    case "jump.takeoffSpeedMps":
      design.jump.takeoffSpeedMps = value;
      return true;
    case "jump.airControl":
      design.jump.airControl = value;
      return true;
    case "jump.coyoteTimeS":
      design.jump.coyoteTimeS = value;
      return true;
    case "jump.jumpBufferS":
      design.jump.jumpBufferS = value;
      return true;
    case "foot.leftSoleOffsetM":
      view.sole.left.offsetM = value;
      return true;
    case "foot.rightSoleOffsetM":
      view.sole.right.offsetM = value;
      return true;
    case "foot.leftContactOffsetM":
      design.foot.leftContactOffsetM = value;
      return true;
    case "foot.rightContactOffsetM":
      design.foot.rightContactOffsetM = value;
      return true;
    case "preview.pelvisOffsetM":
      preview.pelvisOffsetM = value;
      return true;
    case "preview.rootMotionScale":
      preview.rootMotionScale = value;
      return true;
    case "preview.clipPlaybackScale":
      preview.clipPlaybackScale = value;
      return true;
    case "external.impulse":
      if (external === undefined) return false;
      external.impulse[component] = value;
      return true;
    case "external.offset":
      if (external === undefined) return false;
      external.offset[component] = value;
      return true;
    case "external.onset":
      if (external === undefined) return false;
      external.onset = value;
      return true;
    case "external.duration":
      if (external === undefined) return false;
      external.duration = value;
      return true;
    default:
      return false;
  }
}

/** Context needed to compute derived rows. */
export interface DerivedContext {
  profile: LocomotionProfile;
  tuning: TuningSettings;
  settings: AnalysisSettings;
  design: DesignReferences;
  preview: PreviewSettings;
  gravityMps2: number;
  analysis: AnalysisResult | null;
  derived: Record<string, AnimationDerived>;
}

/** One read-only row in the parameter panel. */
export interface DerivedRowSpec {
  id: string;
  group: string;
  label: string;
  unit: string;
  precision: number;
  /** One row per ladder animation. */
  perAnimation?: boolean;
  /** One row per foot, in addition to the combined row. */
  perFoot?: boolean;
  description: string;
  compute: (context: DerivedContext, animationId: string | undefined, foot: Foot | undefined) => number | null;
}

function meanOf(values: Array<number | null>): number | null {
  const finite = values.filter((value): value is number => value !== null && Number.isFinite(value));
  if (finite.length === 0) return null;
  return finite.reduce((sum, value) => sum + value, 0) / finite.length;
}

function contactsOf(context: DerivedContext, animationId: string | undefined, foot: Foot | undefined) {
  const animation = animationId === undefined ? undefined : context.derived[animationId];
  if (animation === undefined) return [];
  return foot === undefined ? animation.contacts : animation.contacts.filter((contact) => contact.part === foot);
}

/** Derived rows, in display order. */
export const DERIVED_ROWS: readonly DerivedRowSpec[] = [
  {
    id: "derived.operatingSpeed",
    group: "animation",
    get label() { return t("profile-derived-operating-speed"); },
    unit: "m/s",
    precision: 3,
    perAnimation: true,
    get description() { return t("profile-derived-operating-speed-desc"); },
    compute: (context, animationId) => (animationId === undefined ? null : context.derived[animationId]?.operatingSpeedMps ?? null),
  },
  {
    id: "derived.cycleNetImpulse",
    group: "animation",
    get label() { return t("profile-derived-cycle-net-impulse"); },
    unit: "N·s",
    precision: 1,
    perAnimation: true,
    get description() { return t("profile-derived-cycle-net-impulse-desc"); },
    compute: (context, animationId) => (animationId === undefined ? null : context.derived[animationId]?.cycleNetImpulseNs ?? null),
  },
  {
    id: "derived.speedCap",
    group: "animation",
    get label() { return t("profile-derived-speed-cap"); },
    unit: "m/s",
    precision: 3,
    perAnimation: true,
    get description() { return t("profile-derived-speed-cap-desc"); },
    compute: (context, animationId) => (animationId === undefined ? null : context.derived[animationId]?.speedCapMps ?? null),
  },
  {
    id: "derived.theoreticalSpeed",
    group: "animation",
    get label() { return t("profile-derived-theoretical-speed"); },
    unit: "m/s",
    precision: 3,
    perAnimation: true,
    get description() { return t("profile-derived-theoretical-speed-desc"); },
    compute: (context, animationId) => (animationId === undefined ? null : context.derived[animationId]?.speedCapMps ?? null),
  },
  {
    id: "derived.capHeadroom",
    group: "animation",
    get label() { return t("profile-derived-cap-headroom"); },
    unit: "m/s",
    precision: 3,
    perAnimation: true,
    get description() { return t("profile-derived-cap-headroom-desc"); },
    compute: (context, animationId) => {
      if (animationId === undefined) return null;
      const entry = context.derived[animationId];
      if (entry === undefined || entry.operatingSpeedMps === null) return null;
      return entry.speedCapMps - entry.operatingSpeedMps;
    },
  },
  {
    id: "derived.phaseRate",
    group: "animation",
    get label() { return t("profile-derived-phase-rate"); },
    unit: "Hz",
    precision: 3,
    perAnimation: true,
    get description() { return t("profile-derived-phase-rate-desc"); },
    compute: (context, animationId) => (animationId === undefined ? null : context.derived[animationId]?.phaseRateHz ?? null),
  },
  {
    id: "derived.deltaV",
    group: "animation",
    get label() { return t("profile-derived-delta-v"); },
    unit: "m/s",
    precision: 4,
    perAnimation: true,
    get description() { return t("profile-derived-delta-v-desc"); },
    compute: (context, animationId) => meanOf(contactsOf(context, animationId, undefined).map((contact) => contact.deltaVPerPlantMps)),
  },
  {
    id: "derived.acceleration",
    group: "animation",
    get label() { return t("profile-derived-acceleration"); },
    unit: "m/s²",
    precision: 2,
    perAnimation: true,
    get description() { return t("profile-derived-acceleration-desc"); },
    compute: (context, animationId) => (animationId === undefined ? null : context.derived[animationId]?.meanAccelerationMps2 ?? null),
  },
  {
    id: "derived.peakForce",
    group: "animation",
    get label() { return t("profile-derived-peak-force"); },
    unit: "N",
    precision: 0,
    perAnimation: true,
    perFoot: true,
    get description() { return t("profile-derived-peak-force-desc"); },
    compute: (context, animationId, foot) => meanOf(contactsOf(context, animationId, foot).map((contact) => contact.peakForceN)),
  },
  {
    id: "derived.meanForce",
    group: "animation",
    get label() { return t("profile-derived-mean-force"); },
    unit: "N",
    precision: 0,
    perAnimation: true,
    perFoot: true,
    get description() { return t("profile-derived-mean-force-desc"); },
    compute: (context, animationId, foot) => meanOf(contactsOf(context, animationId, foot).map((contact) => contact.meanForceN)),
  },
  {
    id: "derived.coneUse",
    group: "animation",
    get label() { return t("profile-derived-cone-use"); },
    unit: "",
    precision: 3,
    perAnimation: true,
    perFoot: true,
    get description() { return t("profile-derived-cone-use-desc"); },
    compute: (context, animationId, foot) => meanOf(contactsOf(context, animationId, foot).map((contact) => contact.coneUsePeak)),
  },
  {
    id: "derived.requiredFriction",
    group: "animation",
    get label() { return t("profile-derived-required-friction"); },
    unit: "",
    precision: 2,
    perAnimation: true,
    perFoot: true,
    get description() { return t("profile-derived-required-friction-desc"); },
    compute: (context, animationId, foot) => {
      const values = contactsOf(context, animationId, foot)
        .map((contact) => contact.requiredFriction)
        .filter((value): value is number => value !== null && Number.isFinite(value));
      return values.length === 0 ? null : Math.max(...values);
    },
  },
  {
    id: "derived.deliveryWindow",
    group: "animation",
    get label() { return t("profile-derived-delivery-window"); },
    unit: "s",
    precision: 3,
    perAnimation: true,
    perFoot: true,
    get description() { return t("profile-derived-delivery-window-desc"); },
    compute: (context, animationId, foot) => meanOf(contactsOf(context, animationId, foot).map((contact) => contact.deliveryWindowS)),
  },
  {
    id: "derived.powerDraw",
    group: "animation",
    get label() { return t("profile-derived-power-draw"); },
    unit: "W",
    precision: 0,
    perAnimation: true,
    get description() { return t("profile-derived-power-draw-desc"); },
    compute: (context, animationId) => (animationId === undefined ? null : context.derived[animationId]?.powerDrawW ?? null),
  },
  {
    id: "derived.turnRadius",
    group: "animation",
    get label() { return t("profile-derived-turn-radius"); },
    unit: "m",
    precision: 2,
    perAnimation: true,
    get description() { return t("profile-derived-turn-radius-desc"); },
    compute: (context, animationId) => (animationId === undefined ? null : context.derived[animationId]?.turnRadiusM ?? null),
  },
  {
    id: "derived.jumpHeightFromTakeoff",
    group: "jump",
    get label() { return t("profile-derived-jump-height-from-takeoff"); },
    unit: "m",
    precision: 2,
    get description() { return t("profile-derived-jump-height-from-takeoff-desc"); },
    compute: (context) => {
      const speed = context.design.jump.takeoffSpeedMps;
      const gravity = context.settings.gravityMps2;
      if (!(gravity > 0)) return null;
      return (speed * speed) / (2 * gravity);
    },
  },
  {
    id: "derived.contactThreshold",
    group: "foot",
    get label() { return t("profile-derived-contact-threshold"); },
    unit: "m",
    precision: 3,
    perFoot: true,
    get description() { return t("profile-derived-contact-threshold-desc"); },
    compute: (context, _animationId, foot) => {
      const offset =
        foot === "right"
          ? context.design.foot.rightContactOffsetM
          : context.design.foot.leftContactOffsetM;
      return context.settings.contactHeightToleranceM + offset;
    },
  },
];
