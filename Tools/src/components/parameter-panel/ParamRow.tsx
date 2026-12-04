import { useEffect, useState } from "react";
import { useStudioStore } from "../../state/studioStore";
import type { ActionResult } from "../../state/studioStore";
import type { ParamContext, ParamAnimationView } from "../../core/profile/paramAccess";
import type { ParamSpec } from "../../core/profile/params";
import type { Suggestion } from "../../types/profile";
import { formatSigned, formatUnit, NOT_AVAILABLE } from "../../lib/format";
import { NumberField } from "../common/NumberField";
import { suggestionBlockedReason, suggestionDelta } from "./paramRows";
import { ParamResetButton } from "./ResetButton";
import { useT } from "../../i18n/react";
import "./ParameterPanel.css";

export interface ParamRowProps {
  /** Current mutable view, needed to resolve this row's default for the reset button. */
  view: ParamAnimationView;
  spec: ParamSpec;
  context: ParamContext;
  value: number | null;
  naReason?: string;
  suggestion?: Suggestion;
  analysisReady: boolean;
  disabledReason?: string;
  /** Override for rows whose catalog label lacks the state or foot context. */
  label?: string;
  onCommit: (specId: string, context: ParamContext, value: number) => ActionResult;
}

interface FlashState {
  tone: "ok" | "error";
  text: string;
}

/** One editable parameter row: the field, its suggestion, the delta, and the adopt button. */
export function ParamRow({
  view,
  spec,
  context,
  value,
  naReason,
  suggestion,
  analysisReady,
  disabledReason,
  label,
  onCommit,
}: ParamRowProps): React.JSX.Element {
  const t = useT();
  const [flash, setFlash] = useState<FlashState | null>(null);

  useEffect(() => {
    if (flash === null) return;
    const timer = window.setTimeout(() => setFlash(null), 2600);
    return () => window.clearTimeout(timer);
  }, [flash]);

  const onAdopt = (): void => {
    if (suggestion === undefined) return;
    const result = useStudioStore.getState().adoptSuggestion(suggestion);
    setFlash(result.ok
      ? { tone: "ok", text: t("param-adopt-ok") }
      : { tone: "error", text: result.message ?? t("param-adopt-rejected") });
  };

  const delta = suggestionDelta(suggestion, value);
  const blockedReason = suggestion === undefined ? null : suggestionBlockedReason(spec, suggestion, value, analysisReady);
  const deltaText = delta === null
    ? NOT_AVAILABLE
    : delta === 0
      ? t("param-delta-same")
      : formatSigned(delta, spec.unit, spec.precision);

  return (
    <div className="pp-param-row">
      <NumberField
        label={label ?? spec.label}
        value={value}
        unit={spec.unit}
        min={spec.min}
        max={spec.max}
        step={spec.step}
        precision={spec.precision}
        integer={spec.integer}
        description={spec.description}
        naReason={naReason}
        disabled={disabledReason !== undefined}
        disabledReason={disabledReason}
        unitInInput
        dragAdjust
        action={
          <ParamResetButton
            view={view}
            spec={spec}
            context={context}
            value={value}
            onReset={(next) => onCommit(spec.id, context, next)}
          />
        }
        onCommit={(next) => onCommit(spec.id, context, next)}
      />
      {suggestion !== undefined && (
        <div className="pp-suggest">
          <div className="pp-suggest-main">
            <span className="pp-suggest-label">{t("param-suggest-label")}</span>
            <span className="pp-suggest-value mono">{formatUnit(suggestion.value, suggestion.unit, spec.precision)}</span>
            <span className={"pp-suggest-delta mono" + (delta === 0 ? " pp-suggest-delta--same" : "")}>Δ {deltaText}</span>
            <button
              type="button"
              className="btn btn--accent pp-adopt"
              disabled={blockedReason !== null}
              title={blockedReason ?? t("param-adopt-hint")}
              onClick={onAdopt}
            >
              {t("param-adopt")}
            </button>
          </div>
          <p className="pp-suggest-basis">{t("param-suggest-basis", { basis: suggestion.basis })}</p>
          {blockedReason !== null && flash === null && <p className="pp-suggest-warn">{blockedReason}</p>}
          {flash !== null && (
            <p className={"pp-suggest-flash pp-suggest-flash--" + flash.tone} role="status">{flash.text}</p>
          )}
        </div>
      )}
    </div>
  );
}
