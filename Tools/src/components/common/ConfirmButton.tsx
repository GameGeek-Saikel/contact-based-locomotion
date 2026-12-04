import { useEffect, useRef, useState } from "react";
import { useT } from "../../i18n/react";
import "./ConfirmButton.css";

export interface ConfirmButtonProps {
  label: string;
  /** Label shown while the button waits for the second click. */
  confirmLabel: string;
  onConfirm: () => void;
  className?: string;
  disabled?: boolean;
  disabledReason?: string;
  /** How long the armed state stays open, ms. */
  timeoutMs?: number;
}

/**
 * Two-step destructive button. The first click arms it and starts a timer; the second click
 * runs the action. It replaces the native confirm dialog so errors stay inside the app.
 */
export function ConfirmButton({
  label,
  confirmLabel,
  onConfirm,
  className = "btn btn--danger",
  disabled,
  disabledReason,
  timeoutMs = 4000,
}: ConfirmButtonProps): React.JSX.Element {
  const t = useT();
  const [armed, setArmed] = useState(false);
  const timer = useRef<number | null>(null);

  const disarm = (): void => {
    setArmed(false);
    if (timer.current !== null) {
      window.clearTimeout(timer.current);
      timer.current = null;
    }
  };

  useEffect(() => () => {
    if (timer.current !== null) window.clearTimeout(timer.current);
  }, []);

  const onClick = (): void => {
    if (disabled === true) return;
    if (!armed) {
      setArmed(true);
      if (timer.current !== null) window.clearTimeout(timer.current);
      timer.current = window.setTimeout(() => {
        timer.current = null;
        setArmed(false);
      }, timeoutMs);
      return;
    }
    disarm();
    onConfirm();
  };

  return (
    <span className={"ctl-confirm" + (armed ? " ctl-confirm--armed" : "")}>
      <button
        type="button"
        className={className}
        disabled={disabled === true}
        title={disabled === true ? disabledReason : armed ? t("ui-confirm-hint") : undefined}
        aria-live="polite"
        onClick={onClick}
        onBlur={disarm}
        onKeyDown={(event) => { if (event.key === "Escape") disarm(); }}
      >
        {armed ? confirmLabel : label}
      </button>
    </span>
  );
}
