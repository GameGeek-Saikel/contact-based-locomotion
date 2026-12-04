import type { DerivedContext, DerivedRowSpec } from "../../core/profile/paramAccess";
import type { Foot } from "../../types/common";
import { formatUnit } from "../../lib/format";
import { useFieldHint } from "../common/FieldHint";
import "./ParameterPanel.css";

export interface DerivedRowProps {
  row: DerivedRowSpec;
  context: DerivedContext;
  animationId?: string;
}

/** Read-only derived value from DERIVED_ROWS. The formulas live in core/profile/derive.ts. */
export function DerivedRow({ row, context, animationId }: DerivedRowProps): React.JSX.Element {
  const hint = useFieldHint(row.description);
  const combined = row.compute(context, animationId, undefined);
  const left = row.perFoot === true ? row.compute(context, animationId, "left" as Foot) : null;
  const right = row.perFoot === true ? row.compute(context, animationId, "right" as Foot) : null;
  const feetText = row.perFoot === true
    ? "L " + formatUnit(left, row.unit, row.precision) + " · R " + formatUnit(right, row.unit, row.precision)
    : null;

  return (
    <div className="pp-derived" {...hint.handlers}>
      <span className="pp-derived-label">{row.label}</span>
      <span className="pp-derived-value mono">{formatUnit(combined, row.unit, row.precision)}</span>
      {feetText !== null && <span className="pp-derived-feet mono">{feetText}</span>}
      {hint.portal}
    </div>
  );
}