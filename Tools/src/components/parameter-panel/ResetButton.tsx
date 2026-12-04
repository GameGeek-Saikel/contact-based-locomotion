import type { ParamContext, ParamAnimationView } from "../../core/profile/paramAccess";
import type { ParamSpec } from "../../core/profile/params";
import { formatUnit } from "../../lib/format";
import { ResetButton } from "../common/ResetButton";
import { defaultParamValue } from "./paramRows";
import { useT } from "../../i18n/react";
import "./ParameterPanel.css";

/** Tolerance for "this row still holds its default". */
const VALUE_EPSILON = 1e-9;

export interface ParamResetButtonProps {
  view: ParamAnimationView;
  spec: ParamSpec;
  context: ParamContext;
  value: number | null;
  onReset: (value: number) => void;
}

/** Row reset control; renders nothing when the row has no default or already holds it. */
export function ParamResetButton({
  view,
  spec,
  context,
  value,
  onReset,
}: ParamResetButtonProps): React.JSX.Element | null {
  const t = useT();
  const fallback = defaultParamValue(view, spec.id, context);
  if (value === null || fallback === null) return null;
  if (Math.abs(value - fallback) < VALUE_EPSILON) return null;
  return (
    <ResetButton
      label={t("param-reset-default", {
        label: spec.label,
        value: formatUnit(fallback, spec.unit, spec.precision),
      })}
      onReset={() => onReset(fallback)}
    />
  );
}
