import { useId, useState } from "react";
import type { ReactNode } from "react";
import { useStudioStore } from "../../state/studioStore";
import { ANALYSIS_SETTING_SPECS, TUNING_SETTING_SPECS, readAnalysisSetting, readTuningSetting } from "../../core/settings/specs";
import { createDefaultAnalysisSettings, createDefaultTuningSettings } from "../../types/settings";
import { Collapsible } from "../common/Collapsible";
import { useFieldHint } from "../common/FieldHint";
import { NumberField } from "../common/NumberField";
import type { FieldCommitResult } from "../common/NumberField";
import { ResetButton } from "../common/ResetButton";
import type { SelectOption } from "../common/SelectField";
import { BoneSlotSection, SoleSection } from "./RigSections";
import { t } from "../../i18n";
import { useT } from "../../i18n/react";
import "./DebugPanel.css";

const DEFAULT_SETTINGS = createDefaultAnalysisSettings();
const DEFAULT_TUNING = createDefaultTuningSettings();

/** Tolerance for "this row still holds its default". */
const VALUE_EPSILON = 1e-9;

interface EnumSetting {
  id: string;
  label: string;
  description: string;
  options: readonly SelectOption[];
}

/** Enum rows live at module scope, so their labels and options are getters. */
const ENUM_SETTINGS: readonly EnumSetting[] = [
  {
    id: "upAxis",
    get label(): string { return t("settings-ui-up-axis-label"); },
    get description(): string { return t("settings-ui-up-axis-description"); },
    options: [
      { value: "0", label: "Y-up" },
      { value: "1", label: "Z-up" },
    ],
  },
  {
    id: "contactMode",
    get label(): string { return t("settings-ui-contact-mode-label"); },
    get description(): string { return t("settings-ui-contact-mode-description"); },
    get options(): readonly SelectOption[] {
      return [
        { value: "0", label: t("settings-ui-contact-mode-both") },
        { value: "1", label: t("settings-ui-contact-mode-any") },
      ];
    },
  },
  {
    id: "rootMotionMode",
    get label(): string { return t("settings-ui-root-motion-mode-label"); },
    get description(): string { return t("settings-ui-root-motion-mode-description"); },
    get options(): readonly SelectOption[] {
      return [
        { value: "0", label: t("settings-ui-root-motion-mode-auto") },
        { value: "1", label: t("settings-ui-root-motion-mode-root") },
        { value: "2", label: t("settings-ui-root-motion-mode-in-place") },
      ];
    },
  },
];

function enumSetting(id: string): EnumSetting | undefined {
  return ENUM_SETTINGS.find((entry) => entry.id === id);
}

/** Trailing reset control for one row; absent while the row holds its default. */
function rowReset(
  label: string,
  value: number | null,
  fallback: number | null,
  onReset: (value: number) => void,
): ReactNode {
  if (value === null || fallback === null) return undefined;
  if (Math.abs(value - fallback) < VALUE_EPSILON) return undefined;
  return <ResetButton label={t("settings-ui-reset-label", { label })} onReset={() => onReset(fallback)} />;
}

/** One enum row: the setting name on the left, the select and its reset on the right. */
function EnumRow({ setting, value, error, action, onChange }: {
  setting: EnumSetting;
  value: string;
  error?: string;
  action?: ReactNode;
  onChange: (value: string) => void;
}): React.JSX.Element {
  const selectId = useId();
  const hint = useFieldHint(setting.description);

  return (
    <div className="ctl-field" {...hint.handlers}>
      <div className="ctl-field-label-row">
        <label className="ctl-field-label" htmlFor={selectId}>{setting.label}</label>
      </div>
      <select
        id={selectId}
        className="ctl-field-select"
        value={value}
        onChange={(event) => onChange(event.target.value)}
      >
        {setting.options.map((option) => (
          <option key={option.value} value={option.value} disabled={option.disabled === true}>
            {option.label}
          </option>
        ))}
      </select>
      {action !== undefined && <span className="ctl-field-action">{action}</span>}
      {error !== undefined && <p className="ctl-field-error" role="alert">{error}</p>}
      {hint.portal}
    </div>
  );
}

/** Settings tab: bone mapping, sole estimates, analysis thresholds, and project tuning. */
export function SettingsTab(): React.JSX.Element {
  const t = useT();
  const settings = useStudioStore((state) => state.settings);
  const tuning = useStudioStore((state) => state.tuning);
  // Number fields report their own rejection inline; a select has no error slot of its own.
  const [selectErrors, setSelectErrors] = useState<Record<string, string>>({});

  const commitAnalysis = (id: string, value: number): FieldCommitResult =>
    useStudioStore.getState().updateAnalysisSetting(id, value);

  const commitSelect = (id: string, value: string): void => {
    const result = useStudioStore.getState().updateAnalysisSetting(id, Number(value));
    setSelectErrors((previous) => {
      const next = { ...previous };
      if (result.ok) delete next[id];
      else next[id] = result.message ?? t("settings-ui-value-rejected");
      return next;
    });
  };

  const commitTuning = (id: string, value: number): FieldCommitResult =>
    useStudioStore.getState().updateTuning(id, value);

  return (
    <div className="dbg-tab">
      <BoneSlotSection />
      <SoleSection />

      <Collapsible
        title={t("settings-ui-analysis-title")}
        storageKey="dbg-physics-analysis"
        info={t("settings-ui-analysis-info")}
      >
        {ANALYSIS_SETTING_SPECS.map((spec) => {
          const en = enumSetting(spec.id);
          const value = readAnalysisSetting(settings, spec.id);
          const fallback = readAnalysisSetting(DEFAULT_SETTINGS, spec.id);
          const action = rowReset(spec.label, value, fallback, (next) => { commitAnalysis(spec.id, next); });
          if (en !== undefined) {
            return (
              <EnumRow
                key={spec.id}
                setting={en}
                value={String(value ?? 0)}
                error={selectErrors[spec.id]}
                action={action}
                onChange={(next) => commitSelect(spec.id, next)}
              />
            );
          }
          return (
            <NumberField
              key={spec.id}
              label={spec.label}
              value={value}
              unit={spec.unit}
              min={spec.min}
              max={spec.max}
              step={spec.step}
              precision={spec.precision}
              integer={spec.integer}
              description={spec.description}
              unitInInput
              dragAdjust
              action={action}
              onCommit={(next) => commitAnalysis(spec.id, next)}
            />
          );
        })}
      </Collapsible>

      <Collapsible
        title={t("settings-ui-tuning-title")}
        storageKey="dbg-physics-tuning"
        info={t("settings-ui-tuning-info")}
      >
        {TUNING_SETTING_SPECS.map((spec) => {
          const value = readTuningSetting(tuning, spec.id);
          const fallback = readTuningSetting(DEFAULT_TUNING, spec.id);
          const action = rowReset(spec.label, value, fallback, (next) => { commitTuning(spec.id, next); });
          return (
            <NumberField
              key={spec.id}
              label={spec.label}
              value={value}
              unit={spec.unit}
              min={spec.min}
              max={spec.max}
              step={spec.step}
              precision={spec.precision}
              integer={spec.integer}
              description={spec.description}
              unitInInput
              dragAdjust
              action={action}
              onCommit={(next) => commitTuning(spec.id, next)}
            />
          );
        })}
      </Collapsible>
    </div>
  );
}
