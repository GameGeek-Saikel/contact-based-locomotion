import { useId, useState } from "react";
import type { ParamContext, ParamAnimationView } from "../../core/profile/paramAccess";
import { readParam } from "../../core/profile/paramAccess";
import type { ParamSpec } from "../../core/profile/params";
import type { ActionResult } from "../../state/studioStore";
import { NumberField } from "../common/NumberField";
import { ResetButton } from "../common/ResetButton";
import { defaultParamValue } from "./paramRows";
import { ParamRow } from "./ParamRow";
import { useT } from "../../i18n/react";
import "./ParameterPanel.css";

export interface VectorFieldEntry {
  spec: ParamSpec;
  label: string;
  context: ParamContext;
}

const AXIS_DIRECTION_ID: Record<string, string> = {
  X: "vector-axis-x-direction",
  Y: "vector-axis-y-direction",
  Z: "vector-axis-z-direction",
};

export interface InlineVectorRowProps {
  /** Visible row label, for example 冲量. */
  label: string;
  entries: readonly VectorFieldEntry[];
  view: ParamAnimationView;
  commit: (specId: string, context: ParamContext, value: number) => ActionResult;
}

/** One labeled row with the vector components laid out inline as X / Y / Z. */
export function InlineVectorRow({ label, entries, view, commit }: InlineVectorRowProps): React.JSX.Element {
  const t = useT();
  const menuId = useId() + "-impulse-reset";
  const [menuOpen, setMenuOpen] = useState(false);
  const values = entries.map((entry) => readParam(view, entry.spec.id, entry.context));
  const defaults = entries.map((entry) => defaultParamValue(view, entry.spec.id, entry.context));
  const canReset = values.every((value) => value !== null) && defaults.every((value) => value !== null);
  const changed = entries.some((_entry, index) => {
    const value = values[index] ?? null;
    const fallback = defaults[index] ?? null;
    return value !== null && fallback !== null && Math.abs(value - fallback) > 1e-9;
  });

  const reset = (): void => {
    entries.forEach((entry, index) => {
      const fallback = defaults[index] ?? null;
      if (fallback !== null) commit(entry.spec.id, entry.context, fallback);
    });
  };

  return (
    <div className="pp-inline-vector-wrap">
      <div className="ctl-field pp-inline-vector">
        <button
          type="button"
          className="pp-row-toggle pp-inline-vector-toggle"
          aria-expanded={menuOpen}
          aria-controls={menuId}
          title={menuOpen ? t("vector-toggle-collapse") : t("vector-toggle-expand")}
          onClick={() => setMenuOpen((open) => !open)}
        >
          <span className={"ctl-collapse-caret" + (menuOpen ? " ctl-collapse-caret--open" : "")} aria-hidden="true">
            <svg viewBox="0 0 16 16" width="10" height="10">
              <path d="M6 3L11 8L6 13Z" fill="currentColor" />
            </svg>
          </span>
        </button>
        <div className="ctl-field-label-row">
          <span className="ctl-field-label">{label}</span>
        </div>
        <div className="pp-inline-vector-inputs">
          {entries.map((entry, index) => {
            const value = values[index] ?? null;
            const directionId = AXIS_DIRECTION_ID[entry.label];
            const direction = directionId === undefined ? undefined : t(directionId);
            return (
              <div className={"pp-inline-vector-cell pp-inline-vector-cell--" + entry.label.toLowerCase()} key={entry.spec.id + ":" + entry.label}>
                <span
                  className="pp-inline-vector-swatch"
                  title={direction === undefined
                    ? t("vector-axis-hint", { axis: entry.label })
                    : t("vector-axis-hint-direction", { axis: entry.label, direction })}
                  aria-hidden="true"
                />
                <NumberField
                  label={entry.label}
                  value={value}
                  min={entry.spec.min}
                  max={entry.spec.max}
                  step={entry.spec.step}
                  precision={entry.spec.precision}
                  description={t("vector-axis-description", { axis: entry.label, description: entry.spec.description })}
                  compact
                  labelHidden
                  slider={false}
                  dragAdjust
                  onCommit={(next) => commit(entry.spec.id, entry.context, next)}
                />
              </div>
            );
          })}
        </div>
        <span className="ctl-field-action">
          {canReset && changed && (
            <ResetButton label={t("vector-reset-default", { label })} onReset={reset} />
          )}
        </span>
      </div>
      {menuOpen && (
        <div className="pp-impulse-expanded" id={menuId} role="group" aria-label={t("vector-components-label", { label })}>
          {entries.map((entry, index) => (
            <ParamRow
              key={entry.spec.id + ":" + entry.label}
              view={view}
              spec={entry.spec}
              context={entry.context}
              value={values[index] ?? null}
              label={entry.label}
              analysisReady={false}
              onCommit={commit}
            />
          ))}
        </div>
      )}
    </div>
  );
}
