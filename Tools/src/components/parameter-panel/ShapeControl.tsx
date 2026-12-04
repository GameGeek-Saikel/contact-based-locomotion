import { useEffect, useId, useMemo, useState } from "react";
import type { DeliveryShape } from "../../types/profile";
import {
  MAX_SHAPE_SAMPLES,
  createShape,
  shapeCumulative,
  validateShape,
} from "../../core/profile/shape";
import { useT } from "../../i18n/react";
import { useFieldHint } from "../common/FieldHint";
import { ResetButton } from "../common/ResetButton";
import "./ParameterPanel.css";

/** Points the shape preview samples. */
const PREVIEW_POINTS = 64;

/** Cumulative polyline and filled area for the preview, in a 0..100 view box. */
function previewGeometry(shape: readonly number[]): { points: string; area: string; endY: number } {
  const points: string[] = [];
  for (let index = 0; index <= PREVIEW_POINTS; index += 1) {
    const u = index / PREVIEW_POINTS;
    const x = u * 100;
    const y = ((1 - shapeCumulative(shape, u)) / 2) * 100;
    points.push(x.toFixed(2) + "," + y.toFixed(2));
  }
  const endY = ((1 - shapeCumulative(shape, 1)) / 2) * 100;
  return {
    points: points.join(" "),
    area: "M0,50 L" + points.join(" L") + " L100,50 Z",
    endY,
  };
}

/** One numeric sample row; commits on blur or Enter so a store write is not made per keystroke. */
function SampleRow(props: {
  index: number;
  count: number;
  value: number;
  low: number;
  onCommit: (value: number) => void;
}): React.JSX.Element {
  const t = useT();
  const { index, count, value, low, onCommit } = props;
  const [draft, setDraft] = useState(String(Number(value.toFixed(4))));

  useEffect(() => {
    setDraft(String(Number(value.toFixed(4))));
  }, [value]);

  const commit = (): void => {
    const parsed = Number(draft);
    if (!Number.isFinite(parsed)) {
      setDraft(String(Number(value.toFixed(4))));
      return;
    }
    const clamped = Math.round(Math.min(1, Math.max(low, parsed)) * 10000) / 10000;
    setDraft(String(clamped));
    if (clamped !== value) onCommit(clamped);
  };

  return (
    <div className="ctl-field pp-shape-sample-row">
      <div className="ctl-field-label-row">
        <span className="ctl-field-label">{t("shape-sample-label", { index: index + 1 })}</span>
      </div>
      <div className="ctl-field-input-row">
        <div className="ctl-field-input-box">
          <input
            className="ctl-field-input"
            type="number"
            step="0.01"
            inputMode="decimal"
            aria-label={t("shape-sample-aria", { index: index + 1, count })}
            value={draft}
            onChange={(event) => setDraft(event.target.value)}
            onBlur={commit}
            onKeyDown={(event) => {
              if (event.key === "Enter") {
                event.preventDefault();
                commit();
                event.currentTarget.blur();
              }
              if (event.key === "Escape") {
                setDraft(String(Number(value.toFixed(4))));
                event.currentTarget.blur();
              }
            }}
          />
        </div>
      </div>
      <span className="ctl-field-action" />
    </div>
  );
}

export interface ShapeControlProps {
  shape: DeliveryShape;
  /** External presets carry no reverse lobe: non-negative, non-decreasing samples. */
  external?: boolean;
  /** Baseline the reset restores; omit to hide the reset action. */
  baseline?: DeliveryShape;
  onChange: (shape: DeliveryShape) => void;
}

/**
 * Signed delivery shape of one row.
 *
 * The samples are the row's only curve: `G(i / L) = shape[i - 1]`, linear between samples. The
 * row stays one compact line until its caret opens the per-sample rows and cumulative preview.
 */
export function ShapeControl({ shape, external = false, baseline, onChange }: ShapeControlProps): React.JSX.Element {
  const t = useT();
  const hint = useFieldHint(t("shape-field-hint"));
  const contentId = useId() + "-shape";
  const [open, setOpen] = useState(false);
  const error = validateShape(shape, external);
  const preview = useMemo(() => previewGeometry(shape), [shape]);
  const low = external ? 0 : -1;
  const canAdd = shape.length < MAX_SHAPE_SAMPLES;
  const canRemove = shape.length > 1;
  const canReset = baseline !== undefined && baseline.length > 0;

  const addSample = (): void => {
    if (!canAdd) return;
    const last = shape[shape.length - 1] ?? 0;
    const before = shape[shape.length - 2] ?? 0;
    // Inserting the midpoint of the final segment keeps the curve unchanged and stays valid.
    onChange([...shape.slice(0, -1), Math.round(((before + last) / 2) * 10000) / 10000, last]);
  };

  const removeSample = (): void => {
    if (!canRemove) return;
    const last = shape[shape.length - 1] ?? 0;
    // Removing the knot before the end keeps the net share and shortens the array.
    onChange([...shape.slice(0, -2), last]);
  };

  return (
    <div className="pp-shape-control pp-inline-vector-wrap">
      <div className="ctl-field pp-shape-field">
        <button
          type="button"
          className="pp-row-toggle pp-shape-toggle"
          aria-expanded={open}
          aria-controls={contentId}
          aria-label={open ? t("vector-toggle-collapse") : t("vector-toggle-expand")}
          title={open ? t("vector-toggle-collapse") : t("vector-toggle-expand")}
          onClick={() => setOpen((previous) => !previous)}
        >
          <span className={"ctl-collapse-caret" + (open ? " ctl-collapse-caret--open" : "")} aria-hidden="true">
            <svg viewBox="0 0 16 16" width="10" height="10">
              <path d="M6 3L11 8L6 13Z" fill="currentColor" />
            </svg>
          </span>
        </button>
        <div className="ctl-field-label-row">
          <span className="ctl-field-label" {...hint.handlers}>{t("shape-field-label")}</span>
        </div>
        <div className="ctl-field-input-row">
          <div className="pp-shape-summary-row">
            <button
              type="button"
              className="pp-shape-btn pp-shape-btn--icon"
              onClick={addSample}
              disabled={!canAdd}
              aria-label={t("shape-add")}
              title={t("shape-add-hint")}
            >
              <svg viewBox="0 0 24 24" width="14" height="14" aria-hidden="true">
                <path d="M12 5v14M5 12h14" fill="none" stroke="currentColor" strokeWidth="2" strokeLinecap="round" />
              </svg>
            </button>
            <svg
              className="pp-shape-summary"
              viewBox="0 0 100 100"
              preserveAspectRatio="none"
              role="img"
              aria-label={t("shape-preview-aria")}
            >
              <line className="pp-shape-zero" x1="0" y1="50" x2="100" y2="50" />
              <polyline className="pp-shape-line" points={preview.points} />
            </svg>
            <button
              type="button"
              className="pp-shape-btn pp-shape-btn--icon"
              onClick={removeSample}
              disabled={!canRemove}
              aria-label={t("shape-remove")}
              title={t("shape-remove-hint")}
            >
              <svg viewBox="0 0 24 24" width="14" height="14" aria-hidden="true">
                <path d="M5 12h14" fill="none" stroke="currentColor" strokeWidth="2" strokeLinecap="round" />
              </svg>
            </button>
          </div>
        </div>
        <span className="ctl-field-action">
          {canReset && (
            <ResetButton
              label={t("shape-reset")}
              onReset={() => onChange([...(baseline ?? createShape())])}
            />
          )}
        </span>
        {hint.portal}
      </div>
      {open && (
        <div className="pp-shape-expanded" id={contentId}>
          {shape.map((value, index) => (
            <SampleRow
              key={index}
              index={index}
              count={shape.length}
              value={value}
              low={low}
              onCommit={(next) => {
                const copy = [...shape];
                copy[index] = next;
                onChange(copy);
              }}
            />
          ))}
          <svg
            className="pp-shape-preview"
            viewBox="0 0 100 100"
            preserveAspectRatio="none"
            role="img"
            aria-label={t("shape-preview-aria")}
          >
            <title>{t("shape-field-hint")}</title>
            <line className="pp-shape-zero" x1="0" y1="50" x2="100" y2="50" />
            <path className="pp-shape-area" d={preview.area} />
            <polyline className="pp-shape-line" points={preview.points} />
            <circle className="pp-shape-end" cx="100" cy={preview.endY.toFixed(2)} r="1.6" />
          </svg>
          {error !== null && <p className="pp-shape-error">{error}</p>}
        </div>
      )}
    </div>
  );
}
