import type { ReactNode } from "react";
import "./EmptyState.css";

export interface EmptyStateProps {
  title: string;
  description?: string;
  /** Extra instruction, for example the accepted file formats. */
  hint?: string;
  /** Action buttons. An empty state without an action is only used when nothing can be done. */
  children?: ReactNode;
  compact?: boolean;
}

/** Blocking or non-blocking empty state with an inline icon. */
export function EmptyState({ title, description, hint, children, compact }: EmptyStateProps): React.JSX.Element {
  return (
    <div className={"ctl-empty" + (compact === true ? " ctl-empty--compact" : "")}>
      <svg className="ctl-empty-icon" viewBox="0 0 48 48" width="34" height="34" aria-hidden="true">
        <rect x="5" y="9" width="38" height="30" rx="3" fill="none" stroke="currentColor" strokeWidth="1.4" strokeDasharray="4 3" />
        <path d="M17 28l6-6 4 4 4-5 5 6" fill="none" stroke="currentColor" strokeWidth="1.4" />
        <circle cx="33" cy="17" r="2.2" fill="currentColor" opacity="0.6" />
      </svg>
      <p className="ctl-empty-title">{title}</p>
      {description !== undefined && <p className="ctl-empty-desc">{description}</p>}
      {hint !== undefined && <p className="ctl-empty-hint">{hint}</p>}
      {children !== undefined && <div className="ctl-empty-actions">{children}</div>}
    </div>
  );
}