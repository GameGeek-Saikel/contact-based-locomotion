import "./ResetButton.css";

export interface ResetButtonProps {
  /** Accessible name; also the tooltip. */
  label: string;
  onReset: () => void;
}

/** Small trailing button that restores one row to its default. */
export function ResetButton({ label, onReset }: ResetButtonProps): React.JSX.Element {
  return (
    <button type="button" className="ctl-reset" title={label} aria-label={label} onClick={onReset}>
      <svg viewBox="0 0 24 24" width="16" height="16" aria-hidden="true">
        <path
          d="M3 12a9 9 0 1 0 9-9 9.75 9.75 0 0 0-6.74 2.74L3 8"
          fill="none"
          stroke="currentColor"
          strokeWidth="2"
          strokeLinecap="round"
          strokeLinejoin="round"
        />
        <path
          d="M3 3v5h5"
          fill="none"
          stroke="currentColor"
          strokeWidth="2"
          strokeLinecap="round"
          strokeLinejoin="round"
        />
      </svg>
    </button>
  );
}
