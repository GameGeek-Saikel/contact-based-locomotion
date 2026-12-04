import { formatNumber } from "../../lib/format";
import { useT } from "../../i18n/react";
import "./ProgressBar.css";

/** Tone of a progress bar. The bar turns red when it passes its limit. */
export type ProgressTone = "accent" | "info" | "ok" | "warn" | "error";

export interface ProgressBarProps {
  /** Current value in the scale defined by `min` and `max`. Null renders an empty bar. */
  value: number | null;
  label: string;
  min?: number;
  max?: number;
  /** Optional red-line position, for example the 0.98 static friction margin. */
  limit?: number | null;
  tone?: ProgressTone;
  valueText?: string;
  showMeta?: boolean;
  compact?: boolean;
}

/** Accessible horizontal bar for analysis progress and static friction capacity use. */
export function ProgressBar({
  value,
  label,
  min = 0,
  max = 1,
  limit = null,
  tone = "info",
  valueText,
  showMeta = true,
  compact = false,
}: ProgressBarProps): React.JSX.Element {
  const t = useT();
  const finite = value !== null && Number.isFinite(value);
  const span = max - min;
  const ratio = finite ? Math.min(1, Math.max(0, (value - min) / (span > 0 ? span : 1))) : 0;
  const limitRatio = limit !== null && limit !== undefined && span > 0 ? Math.min(1, Math.max(0, (limit - min) / span)) : null;
  const overLimit = finite && limit !== null && limit !== undefined && value > limit;
  const effectiveTone: ProgressTone = overLimit ? "error" : tone;
  const text = valueText !== undefined
    ? valueText
    : finite
      ? formatNumber(value, 2) + " / " + formatNumber(max, 2)
      : "N/A";

  return (
    <div className={"ctl-progress" + (compact ? " ctl-progress--compact" : "")}>
      {showMeta && (
        <div className="ctl-progress-meta">
          <span className="ctl-progress-label">{label}</span>
          <span className={"ctl-progress-value mono" + (overLimit ? " ctl-progress-value--over" : "")}>{text}</span>
        </div>
      )}
      <div
        className="ctl-progress-track"
        role="progressbar"
        aria-label={label}
        aria-valuemin={min}
        aria-valuemax={max}
        aria-valuenow={value === null || !Number.isFinite(value) ? undefined : value}
        aria-valuetext={finite ? text : "N/A"}
      >
        <div
          className={"ctl-progress-fill ctl-progress-fill--" + effectiveTone}
          style={{ width: (ratio * 100).toFixed(2) + "%" }}
        />
        {limitRatio !== null && (
          <span
            className="ctl-progress-limit"
            style={{ left: (limitRatio * 100).toFixed(2) + "%" }}
            title={t("ui-progress-limit-title", { value: formatNumber(limit, 3) })}
            aria-hidden="true"
          />
        )}
      </div>
    </div>
  );
}
