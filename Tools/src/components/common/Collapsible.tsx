import { useId, useState } from "react";
import type { ReactNode } from "react";
import { useFieldHint } from "./FieldHint";
import "./Collapsible.css";

export interface CollapsibleProps {
  title: string;
  /** Accessible name for the section, when the visible title needs parent context. */
  ariaLabel?: string;
  /** One-line purpose of the section, rendered as a paragraph under the header. */
  description?: string;
  /** Longer explanation, shown as a hover tip on the header instead of a paragraph. */
  info?: string;
  defaultOpen?: boolean;
  /** Stable key that keeps the open state across tab switches and remounts. */
  storageKey?: string;
  children: ReactNode;
  className?: string;
}

/** Open state survives remounts inside one session, so switching tabs does not collapse sections. */
const openStates = new Map<string, boolean>();

/** Disclosure section with an accessible header button. */
export function Collapsible({
  title,
  ariaLabel,
  description,
  info,
  defaultOpen = true,
  storageKey,
  children,
  className,
}: CollapsibleProps): React.JSX.Element {
  const baseId = useId();
  const contentId = baseId + "-content";
  const hint = useFieldHint(info ?? "");
  const [open, setOpen] = useState<boolean>(() => {
    if (storageKey !== undefined && openStates.has(storageKey)) return openStates.get(storageKey) === true;
    return defaultOpen;
  });

  const toggle = (): void => {
    setOpen((previous) => {
      const next = !previous;
      if (storageKey !== undefined) openStates.set(storageKey, next);
      return next;
    });
  };

  return (
    <section className={"ctl-collapse" + (className === undefined ? "" : " " + className)} aria-label={ariaLabel}>
      <h3 className="ctl-collapse-heading">
        <div className="ctl-collapse-head-row" {...hint.handlers}>
          <button
            type="button"
            className="ctl-collapse-head"
            aria-expanded={open}
            aria-controls={contentId}
            onClick={toggle}
          >
            <span className={"ctl-collapse-caret" + (open ? " ctl-collapse-caret--open" : "")} aria-hidden="true">
              <svg viewBox="0 0 16 16" width="10" height="10">
                <path d="M6 3L11 8L6 13Z" fill="currentColor" />
              </svg>
            </span>
            <span className="ctl-collapse-title">{title}</span>
          </button>
          {hint.portal}
        </div>
      </h3>
      {description !== undefined && open && <p className="ctl-collapse-desc">{description}</p>}
      {open && (
        <div className="ctl-collapse-body" id={contentId}>
          {children}
        </div>
      )}
    </section>
  );
}