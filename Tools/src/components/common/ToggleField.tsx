import { useId } from "react";
import { useFieldHint } from "./FieldHint";
import "./Fields.css";

export interface ToggleFieldProps {
  label: string;
  checked: boolean;
  onChange: (checked: boolean) => void;
  description?: string;
  disabled?: boolean;
  disabledReason?: string;
  compact?: boolean;
}

/** Labelled switch backed by a real checkbox input. */
export function ToggleField({
  label,
  checked,
  onChange,
  description,
  disabled,
  disabledReason,
  compact,
}: ToggleFieldProps): React.JSX.Element {
  const inputId = useId();
  const tipText = [description, disabledReason].filter((part): part is string => part !== undefined && part.length > 0).join(" ");
  const hint = useFieldHint(tipText);

  return (
    <div className={"ctl-toggle-row" + (compact === true ? " ctl-toggle-row--compact" : "")} {...hint.handlers}>
      <label className="ctl-toggle" htmlFor={inputId}>
        <input
          id={inputId}
          className="ctl-toggle-input"
          type="checkbox"
          checked={checked}
          disabled={disabled === true}
          onChange={(event) => onChange(event.target.checked)}
        />
        <span className="ctl-toggle-track" aria-hidden="true"><span className="ctl-toggle-knob" /></span>
        <span className="ctl-toggle-label">{label}</span>
      </label>
      {hint.portal}
    </div>
  );
}