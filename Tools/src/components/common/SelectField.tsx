import { useId } from "react";
import type { ReactNode } from "react";
import { useFieldHint } from "./FieldHint";
import "./Fields.css";

export interface SelectOption {
  value: string;
  label: string;
  disabled?: boolean;
}

export interface SelectFieldProps {
  label: string;
  value: string;
  options: readonly SelectOption[];
  onChange: (value: string) => void;
  description?: string;
  disabled?: boolean;
  disabledReason?: string;
  compact?: boolean;
  /** Optional outer class, for example to adopt the inspector row grid. */
  className?: string;
  /** Optional control rendered in the trailing action column, for example a reset button. */
  action?: ReactNode;
}

/** Labelled native select. Native popups keep keyboard and screen-reader support for free. */
export function SelectField({
  label,
  value,
  options,
  onChange,
  description,
  disabled,
  disabledReason,
  compact,
  className,
  action,
}: SelectFieldProps): React.JSX.Element {
  const selectId = useId();
  const tipText = [description, disabledReason]
    .filter((part): part is string => part !== undefined && part.length > 0)
    .join(" ");
  const hint = useFieldHint(tipText);

  return (
    <div
      className={
        "ctl-field" +
        (compact === true ? " ctl-field--compact" : "") +
        (className === undefined ? "" : " " + className)
      }
      {...hint.handlers}
    >
      <div className="ctl-field-label-row">
        <label className="ctl-field-label" htmlFor={selectId}>{label}</label>
      </div>
      <select
        id={selectId}
        className="ctl-field-select"
        value={value}
        disabled={disabled === true}
        onFocus={() => hint.hide()}
        onChange={(event) => onChange(event.target.value)}
      >
        {options.map((option) => (
          <option key={option.value} value={option.value} disabled={option.disabled === true}>
            {option.label}
          </option>
        ))}
      </select>
      {action !== undefined && <span className="ctl-field-action">{action}</span>}
      {hint.portal}
    </div>
  );
}
