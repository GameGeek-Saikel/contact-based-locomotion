import { useEffect, useId, useState } from "react";
import type { ActionResult } from "../../state/studioStore";
import { useT } from "../../i18n/react";
import "./ParameterPanel.css";

export interface NameFieldProps {
  label: string;
  value: string;
  onCommit: (value: string) => ActionResult;
  disabled?: boolean;
  hint?: string;
}

/** Inline editor for status and preset names. Commits on Enter or blur and reverts on Escape. */
export function NameField({ label, value, onCommit, disabled, hint }: NameFieldProps): React.JSX.Element {
  const t = useT();
  const inputId = useId();
  const [draft, setDraft] = useState(value);
  const [error, setError] = useState<string | null>(null);

  useEffect(() => {
    setDraft(value);
    setError(null);
  }, [value]);

  const commit = (): void => {
    const trimmed = draft.trim();
    if (trimmed === value) {
      setError(null);
      return;
    }
    const result = onCommit(trimmed);
    if (!result.ok) {
      setError(result.message ?? t("param-name-rejected"));
      setDraft(value);
      return;
    }
    setError(null);
  };

  return (
    <div className="ctl-field pp-name-field">
      <div className="ctl-field-label-row">
        <label className="ctl-field-label" htmlFor={inputId}>{label}</label>
        {error !== null && <span className="pp-name-error" role="alert">{error}</span>}
      </div>
      <input
        id={inputId}
        className="ctl-field-input pp-name-input"
        type="text"
        value={draft}
        disabled={disabled === true}
        autoComplete="off"
        spellCheck={false}
        aria-describedby={hint === undefined ? undefined : inputId + "-hint"}
        onChange={(event) => { setDraft(event.target.value); setError(null); }}
        onBlur={commit}
        onKeyDown={(event) => {
          if (event.key === "Enter") { event.preventDefault(); commit(); }
          if (event.key === "Escape") { event.preventDefault(); setDraft(value); setError(null); }
        }}
      />
      {hint !== undefined && <span className="ctl-field-range" id={inputId + "-hint"}>{hint}</span>}
    </div>
  );
}
