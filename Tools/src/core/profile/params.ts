import type { Foot } from "../../types/common";
import { t } from "../../i18n";

/** Sections of the parameter panel, in display order. */
export type ParamGroupId = "character" | "animation" | "external" | "gait" | "jump" | "foot" | "preview";

/** Group metadata for the parameter panel. */
export interface ParamGroupSpec {
  id: ParamGroupId;
  label: string;
  /** One sentence that says what the group owns. */
  description: string;
  /** Note shown under the heading when a group is not part of the profile file. */
}

/** Parameter panel groups. Labels resolve in the active locale on access. */
export const PARAM_GROUPS: readonly ParamGroupSpec[] = [
  {
    id: "character",
    get label() { return t("profile-group-character"); },
    get description() { return t("profile-group-character-desc"); },
  },
  {
    id: "animation",
    get label() { return t("profile-group-animation"); },
    get description() { return t("profile-group-animation-desc"); },
  },
  {
    id: "external",
    get label() { return t("profile-group-external"); },
    get description() { return t("profile-group-external-desc"); },
  },
];

/** What a parameter writes to. */
export type ParamScope = "profile" | "binding" | "design" | "preview" | "rig";

/** A numeric, editable parameter. */
export interface ParamSpec {
  id: string;
  group: ParamGroupId;
  label: string;
  unit: string;
  scope: ParamScope;
  min: number;
  max: number;
  step: number;
  /** Display decimals. */
  precision: number;
  /** Reject non-integers. */
  integer?: boolean;
  /** One row per animation. */
  perAnimation?: boolean;
  /** Limb side for the character strength rows. */
  side?: "left" | "right";
  /** One row per foot. */
  perFoot?: boolean;
  /** One row per contact segment. */
  perContact?: boolean;
  /** One row per external preset and per vector component. */
  perExternal?: boolean;
  /** Vector component index for external presets. */
  component?: 0 | 1 | 2;
  /** Definition, unit, limits, and where the number is used. */
  description: string;
}

/** Editable parameters. Order inside a group is the display order; labels resolve on access. */
export const PARAM_SPECS: readonly ParamSpec[] = [
  {
    id: "character.mass",
    group: "character",
    get label() { return t("profile-param-character-mass"); },
    unit: "kg",
    scope: "profile",
    min: 20,
    max: 200,
    step: 1,
    precision: 1,
    get description() { return t("profile-param-character-mass-desc"); },
  },
  {
    id: "character.turnAccel",
    group: "character",
    get label() { return t("profile-param-turn-accel"); },
    unit: "m/s²",
    scope: "profile",
    min: 0.5,
    max: 20,
    step: 0.1,
    precision: 2,
    get description() { return t("profile-param-turn-accel-desc"); },
  },
  {
    id: "character.pivotRate",
    group: "character",
    get label() { return t("profile-param-pivot-rate"); },
    unit: "deg/s",
    scope: "profile",
    min: 0,
    max: 720,
    step: 5,
    precision: 1,
    get description() { return t("profile-param-pivot-rate-desc"); },
  },
  {
    id: "character.maxForceLeft",
    group: "character",
    side: "left",
    get label() { return t("profile-param-max-force"); },
    unit: "× mg",
    scope: "profile",
    min: 0,
    max: 10,
    step: 0.1,
    precision: 2,
    get description() { return t("profile-param-max-force-desc"); },
  },
  {
    id: "character.maxForceRight",
    group: "character",
    side: "right",
    get label() { return t("profile-param-max-force"); },
    unit: "× mg",
    scope: "profile",
    min: 0,
    max: 10,
    step: 0.1,
    precision: 2,
    get description() { return t("profile-param-max-force-desc"); },
  },
  {
    id: "character.forceRiseLeft",
    group: "character",
    side: "left",
    get label() { return t("profile-param-force-rise"); },
    unit: "s",
    scope: "profile",
    min: 0,
    max: 1,
    step: 0.01,
    precision: 3,
    get description() { return t("profile-param-force-rise-desc"); },
  },
  {
    id: "character.forceRiseRight",
    group: "character",
    side: "right",
    get label() { return t("profile-param-force-rise"); },
    unit: "s",
    scope: "profile",
    min: 0,
    max: 1,
    step: 0.01,
    precision: 3,
    get description() { return t("profile-param-force-rise-desc"); },
  },
  {
    id: "character.peakPowerLeft",
    group: "character",
    side: "left",
    get label() { return t("profile-param-peak-power"); },
    unit: "W/kg",
    scope: "profile",
    min: 0,
    max: 30,
    step: 0.1,
    precision: 1,
    get description() { return t("profile-param-peak-power-desc"); },
  },
  {
    id: "character.peakPowerRight",
    group: "character",
    side: "right",
    get label() { return t("profile-param-peak-power"); },
    unit: "W/kg",
    scope: "profile",
    min: 0,
    max: 30,
    step: 0.1,
    precision: 1,
    get description() { return t("profile-param-peak-power-desc"); },
  },
  {
    id: "contact.onset",
    group: "animation",
    get label() { return t("profile-param-contact-onset"); },
    unit: "s",
    scope: "profile",
    perContact: true,
    min: 0,
    max: 2,
    step: 0.001,
    precision: 3,
    get description() { return t("profile-param-contact-onset-desc"); },
  },
  {
    id: "contact.impulseForward",
    group: "animation",
    get label() { return t("profile-param-impulse-forward"); },
    unit: "N·s",
    scope: "profile",
    perContact: true,
    min: -1000,
    max: 1000,
    step: 0.01,
    precision: 2,
    get description() { return t("profile-param-impulse-forward-desc"); },
  },
  {
    id: "contact.impulseRight",
    group: "animation",
    get label() { return t("profile-param-impulse-right"); },
    unit: "N·s",
    scope: "profile",
    perContact: true,
    min: -1000,
    max: 1000,
    step: 0.01,
    precision: 2,
    get description() { return t("profile-param-impulse-right-desc"); },
  },
  {
    id: "contact.impulseUp",
    group: "animation",
    get label() { return t("profile-param-impulse-up"); },
    unit: "N·s",
    scope: "profile",
    perContact: true,
    min: -1000,
    max: 1000,
    step: 0.01,
    precision: 2,
    get description() { return t("profile-param-impulse-up-desc"); },
  },
  {
    id: "contact.friction",
    group: "animation",
    get label() { return t("profile-param-friction"); },
    unit: "",
    scope: "profile",
    perContact: true,
    min: 0.01,
    max: 100,
    step: 0.01,
    precision: 2,
    get description() { return t("profile-param-friction-desc"); },
  },
  {
    id: "binding.strideM",
    group: "animation",
    get label() { return t("profile-param-stride"); },
    unit: "m",
    scope: "binding",
    perAnimation: true,
    min: 0.1,
    max: 5,
    step: 0.01,
    precision: 3,
    get description() { return t("profile-param-stride-desc"); },
  },
  {
    id: "binding.cadenceMaxHz",
    group: "animation",
    get label() { return t("profile-param-cadence"); },
    unit: "Hz",
    scope: "binding",
    perAnimation: true,
    min: 0.2,
    max: 6,
    step: 0.01,
    precision: 3,
    get description() { return t("profile-param-cadence-desc"); },
  },
  {
    id: "binding.stanceWindowS",
    group: "animation",
    get label() { return t("profile-param-stance"); },
    unit: "s",
    scope: "binding",
    perAnimation: true,
    min: 0.05,
    max: 2,
    step: 0.005,
    precision: 3,
    get description() { return t("profile-param-stance-desc"); },
  },
  {
    id: "binding.solePointCount",
    group: "animation",
    get label() { return t("profile-param-sole-points"); },
    get unit() { return t("profile-unit-sole-points"); },
    scope: "binding",
    perAnimation: true,
    min: 1,
    max: 4,
    step: 1,
    precision: 0,
    integer: true,
    get description() { return t("profile-param-sole-points-desc"); },
  },
  {
    id: "gait.maxFootLiftM",
    group: "gait",
    get label() { return t("profile-param-max-foot-lift"); },
    unit: "m",
    scope: "design",
    min: 0,
    max: 1.5,
    step: 0.01,
    precision: 3,
    get description() { return t("profile-param-max-foot-lift-desc"); },
  },
  {
    id: "gait.footClearanceM",
    group: "gait",
    get label() { return t("profile-param-foot-clearance"); },
    unit: "m",
    scope: "design",
    min: 0,
    max: 0.3,
    step: 0.005,
    precision: 3,
    get description() { return t("profile-param-foot-clearance-desc"); },
  },
  {
    id: "jump.heightM",
    group: "jump",
    get label() { return t("profile-param-jump-height"); },
    unit: "m",
    scope: "design",
    min: 0,
    max: 3,
    step: 0.01,
    precision: 2,
    get description() { return t("profile-param-jump-height-desc"); },
  },
  {
    id: "jump.takeoffSpeedMps",
    group: "jump",
    get label() { return t("profile-param-takeoff-speed"); },
    unit: "m/s",
    scope: "design",
    min: 0,
    max: 10,
    step: 0.05,
    precision: 2,
    get description() { return t("profile-param-takeoff-speed-desc"); },
  },
  {
    id: "jump.airControl",
    group: "jump",
    get label() { return t("profile-param-air-control"); },
    unit: "",
    scope: "design",
    min: 0,
    max: 1,
    step: 0.01,
    precision: 2,
    get description() { return t("profile-param-air-control-desc"); },
  },
  {
    id: "jump.coyoteTimeS",
    group: "jump",
    get label() { return t("profile-param-coyote-time"); },
    unit: "s",
    scope: "design",
    min: 0,
    max: 0.5,
    step: 0.005,
    precision: 3,
    get description() { return t("profile-param-coyote-time-desc"); },
  },
  {
    id: "jump.jumpBufferS",
    group: "jump",
    get label() { return t("profile-param-jump-buffer"); },
    unit: "s",
    scope: "design",
    min: 0,
    max: 0.5,
    step: 0.005,
    precision: 3,
    get description() { return t("profile-param-jump-buffer-desc"); },
  },
  {
    id: "foot.leftSoleOffsetM",
    group: "foot",
    get label() { return t("profile-param-left-sole-offset"); },
    unit: "m",
    scope: "rig",
    min: -0.15,
    max: 0.15,
    step: 0.001,
    precision: 3,
    get description() { return t("profile-param-left-sole-offset-desc"); },
  },
  {
    id: "foot.rightSoleOffsetM",
    group: "foot",
    get label() { return t("profile-param-right-sole-offset"); },
    unit: "m",
    scope: "rig",
    min: -0.15,
    max: 0.15,
    step: 0.001,
    precision: 3,
    get description() { return t("profile-param-right-sole-offset-desc"); },
  },
  {
    id: "preview.pelvisOffsetM",
    group: "foot",
    get label() { return t("profile-param-pelvis-offset"); },
    unit: "m",
    scope: "preview",
    min: -0.5,
    max: 0.5,
    step: 0.005,
    precision: 3,
    get description() { return t("profile-param-pelvis-offset-desc"); },
  },
  {
    id: "foot.leftContactOffsetM",
    group: "foot",
    get label() { return t("profile-param-left-contact-offset"); },
    unit: "m",
    scope: "rig",
    min: -0.1,
    max: 0.1,
    step: 0.001,
    precision: 3,
    get description() { return t("profile-param-left-contact-offset-desc"); },
  },
  {
    id: "foot.rightContactOffsetM",
    group: "foot",
    get label() { return t("profile-param-right-contact-offset"); },
    unit: "m",
    scope: "rig",
    min: -0.1,
    max: 0.1,
    step: 0.001,
    precision: 3,
    get description() { return t("profile-param-right-contact-offset-desc"); },
  },
  {
    id: "preview.rootMotionScale",
    group: "preview",
    get label() { return t("profile-param-root-motion-scale"); },
    unit: "×",
    scope: "preview",
    min: 0,
    max: 4,
    step: 0.05,
    precision: 2,
    get description() { return t("profile-param-root-motion-scale-desc"); },
  },
  {
    id: "preview.clipPlaybackScale",
    group: "preview",
    get label() { return t("profile-param-clip-playback-scale"); },
    unit: "×",
    scope: "preview",
    min: 0,
    max: 4,
    step: 0.05,
    precision: 2,
    get description() { return t("profile-param-clip-playback-scale-desc"); },
  },
  {
    id: "external.impulse",
    group: "external",
    get label() { return t("profile-param-external-impulse"); },
    unit: "N·s",
    scope: "profile",
    perExternal: true,
    component: 0,
    min: -2000,
    max: 2000,
    step: 1,
    precision: 1,
    get description() { return t("profile-param-external-impulse-desc"); },
  },
  {
    id: "external.offset",
    group: "external",
    get label() { return t("profile-param-external-offset"); },
    unit: "m",
    scope: "profile",
    perExternal: true,
    component: 0,
    min: -3,
    max: 3,
    step: 0.01,
    precision: 3,
    get description() { return t("profile-param-external-offset-desc"); },
  },
  {
    id: "external.onset",
    group: "external",
    get label() { return t("profile-param-external-onset"); },
    unit: "s",
    scope: "profile",
    perExternal: true,
    min: 0,
    max: 5,
    step: 0.01,
    precision: 3,
    get description() { return t("profile-param-external-onset-desc"); },
  },
  {
    id: "external.duration",
    group: "external",
    get label() { return t("profile-param-external-duration"); },
    unit: "s",
    scope: "profile",
    perExternal: true,
    min: 0,
    max: 5,
    step: 0.01,
    precision: 3,
    get description() { return t("profile-param-external-duration-desc"); },
  },
];

/** Look up a parameter spec by id. */
export function findParamSpec(id: string): ParamSpec | undefined {
  return PARAM_SPECS.find((spec) => spec.id === id);
}

/** Names of the world axes used for external preset vectors. */
export const AXIS_LABELS: Record<0 | 1 | 2, string> = { 0: "X", 1: "Y", 2: "Z" };

/** Human label for a foot. */
export function footLabel(foot: Foot): string {
  return foot === "left" ? t("profile-foot-left") : t("profile-foot-right");
}
