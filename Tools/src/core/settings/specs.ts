import type { AnalysisSettings, TuningSettings } from "../../types/settings";
import { t } from "../../i18n";

/** One numeric field of the debug panel. */
export interface SettingSpec {
  id: string;
  label: string;
  unit: string;
  min: number;
  max: number;
  step: number;
  precision: number;
  integer?: boolean;
  /** How the value is used. */
  description: string;
}

/** Analysis settings, in display order, grouped the way the debug panel shows them. */
export const ANALYSIS_SETTING_SPECS: readonly SettingSpec[] = [
  {
    id: "gravityMps2",
    get label() { return t("settings-label-gravity"); },
    unit: "m/s²",
    min: 0.5,
    max: 30,
    step: 0.01,
    precision: 2,
    get description() { return t("settings-desc-gravity"); },
  },
  {
    id: "contactHeightToleranceM",
    get label() { return t("settings-label-contact-height-tolerance"); },
    unit: "m",
    min: 0,
    max: 0.3,
    step: 0.001,
    precision: 3,
    get description() { return t("settings-desc-contact-height-tolerance"); },
  },
  {
    id: "penetrationToleranceM",
    get label() { return t("settings-label-penetration-tolerance"); },
    unit: "m",
    min: 0,
    max: 0.2,
    step: 0.001,
    precision: 3,
    get description() { return t("settings-desc-penetration-tolerance"); },
  },
  {
    id: "contactMinFrames",
    get label() { return t("settings-label-contact-min-frames"); },
    get unit() { return t("settings-unit-frames"); },
    min: 1,
    max: 30,
    step: 1,
    precision: 0,
    integer: true,
    get description() { return t("settings-desc-contact-min-frames"); },
  },
  {
    id: "contactMode",
    get label() { return t("settings-label-contact-mode"); },
    unit: "",
    min: 0,
    max: 1,
    step: 1,
    precision: 0,
    integer: true,
    get description() { return t("settings-desc-contact-mode"); },
  },
  {
    id: "contactExitFactor",
    get label() { return t("settings-label-contact-exit-factor"); },
    unit: "×",
    min: 1,
    max: 4,
    step: 0.05,
    precision: 2,
    get description() { return t("settings-desc-contact-exit-factor"); },
  },
  {
    id: "sampleRateHz",
    get label() { return t("settings-label-sample-rate"); },
    unit: "Hz",
    min: 30,
    max: 240,
    step: 1,
    precision: 0,
    integer: true,
    get description() { return t("settings-desc-sample-rate"); },
  },
  {
    id: "smoothingFrames",
    get label() { return t("settings-label-smoothing-frames"); },
    get unit() { return t("settings-unit-sample-frames"); },
    min: 1,
    max: 31,
    step: 2,
    precision: 0,
    integer: true,
    get description() { return t("settings-desc-smoothing-frames"); },
  },
  {
    id: "slipThresholdM",
    get label() { return t("settings-label-slip-threshold"); },
    unit: "m",
    min: 0,
    max: 1,
    step: 0.005,
    precision: 3,
    get description() { return t("settings-desc-slip-threshold"); },
  },
  {
    id: "unitScale",
    get label() { return t("settings-label-unit-scale"); },
    get unit() { return t("settings-unit-meters-per-unit"); },
    min: 0.001,
    max: 100,
    step: 0.001,
    precision: 3,
    get description() { return t("settings-desc-unit-scale"); },
  },
  {
    id: "upAxis",
    get label() { return t("settings-label-up-axis"); },
    unit: "",
    min: 0,
    max: 1,
    step: 1,
    precision: 0,
    integer: true,
    get description() { return t("settings-desc-up-axis"); },
  },
  {
    id: "rootMotionMode",
    get label() { return t("settings-label-root-motion-mode"); },
    unit: "",
    min: 0,
    max: 2,
    step: 1,
    precision: 0,
    integer: true,
    get description() { return t("settings-desc-root-motion-mode"); },
  },
];

/**
 * Project tuning specs used only by the load checks.
 *
 * The friction coefficients and the tick rate are the only project values this studio edits.
 * Terrain limits, the stop speed, and the slip limit stay at their defaults:
 * clips are authored one at a time on flat ground, so those summaries carry no information.
 * The identifiers stay in the hover hints so a reader can still map a row to the CBL field.
 */
export const TUNING_SETTING_SPECS: readonly SettingSpec[] = [
  {
    id: "muStatic",
    get label() { return t("settings-label-mu-static"); },
    unit: "",
    min: 0.05,
    max: 2,
    step: 0.01,
    precision: 2,
    get description() { return t("settings-desc-mu-static"); },
  },
  {
    id: "muKinetic",
    get label() { return t("settings-label-mu-kinetic"); },
    unit: "",
    min: 0.01,
    max: 2,
    step: 0.01,
    precision: 2,
    get description() { return t("settings-desc-mu-kinetic"); },
  },
  {
    id: "tickRateHz",
    get label() { return t("settings-label-tick-rate"); },
    unit: "Hz",
    min: 10,
    max: 240,
    step: 1,
    precision: 0,
    integer: true,
    get description() { return t("settings-desc-tick-rate"); },
  },
];

/** Read one numeric analysis setting by id. */
export function readAnalysisSetting(settings: AnalysisSettings, id: string): number | null {
  switch (id) {
    case "gravityMps2": return settings.gravityMps2;
    case "contactHeightToleranceM": return settings.contactHeightToleranceM;
    case "penetrationToleranceM": return settings.penetrationToleranceM;
    case "contactMinFrames": return settings.contactMinFrames;
    case "contactExitFactor": return settings.contactExitFactor;
    case "contactMode": return settings.contactMode === "both" ? 0 : 1;
    case "sampleRateHz": return settings.sampleRateHz;
    case "smoothingFrames": return settings.smoothingFrames;
    case "slipThresholdM": return settings.slipThresholdM;
    case "unitScale": return settings.unitScale;
    case "upAxis": return settings.upAxis === "Y" ? 0 : 1;
    case "rootMotionMode":
      return settings.rootMotionMode === "auto" ? 0 : settings.rootMotionMode === "root-motion" ? 1 : 2;
    default: return null;
  }
}

/** Read one numeric tuning setting by id. */
export function readTuningSetting(tuning: TuningSettings, id: string): number | null {
  switch (id) {
    case "muStatic": return tuning.muStatic;
    case "muKinetic": return tuning.muKinetic;
    case "tickRateHz": return tuning.tickRateHz;
    case "stopSpeedMps": return tuning.stopSpeedMps;
    case "maxStepHeightM": return tuning.maxStepHeightM;
    case "maxSlopeDeg": return tuning.maxSlopeDeg;
    case "slipLimitM": return tuning.slipLimitM;
    default: return null;
  }
}
