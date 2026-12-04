import type { ReactNode } from "react";
import { useFieldHint } from "../common/FieldHint";
import "./DebugPanel.css";

/** One read-only inspector row: the label on the left, the value on the right. */
export interface InspectorValueRowProps {
  label: ReactNode;
  value: ReactNode;
  /** Row explanation, shown as a hover tip instead of a paragraph. */
  hint?: string;
  /** Use the monospace face for the value. */
  mono?: boolean;
  /** Tint the whole row when the value carries a status, such as confidence. */
  tone?: "success" | "warn" | "error";
  /** Make the whole row a button, for example to seek the timeline or open the log. */
  onClick?: () => void;
}

/**
 * A read-only row: no control and no reset lane. An optional click keeps the same grid
 * while making the row an action, such as seeking the timeline or opening the run log.
 */
export function InspectorValueRow({ label, value, hint, mono = true, tone, onClick }: InspectorValueRowProps): React.JSX.Element {
  const fieldHint = useFieldHint(hint ?? "");
  const className = "ctl-field dbg-value-row" + (onClick === undefined ? "" : " dbg-row-button");
  const content = (
    <>
      <span className="ctl-field-label-row">
        <span className="ctl-field-label">{label}</span>
      </span>
      <span className={"dbg-value" + (mono ? " mono" : "")}>{value}</span>
      {fieldHint.portal}
    </>
  );

  if (onClick === undefined) {
    return (
      <div className={className} data-tone={tone} {...fieldHint.handlers}>
        {content}
      </div>
    );
  }
  return (
    <button type="button" className={className} data-tone={tone} onClick={onClick} {...fieldHint.handlers}>
      {content}
    </button>
  );
}
