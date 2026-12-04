import { useEffect, useId, useRef, useState } from "react";
import type { KeyboardEvent, PointerEvent, ReactNode } from "react";
import { useFieldHint } from "./FieldHint";
import { useT } from "../../i18n/react";
import {
  clampNumber,
  formatFieldValue,
  formatRangeHint,
  parseNumberText,
  stepValue,
} from "./controlsUtils";
import { roundTo } from "../../lib/misc";
import "./Fields.css";

/** Result a field handler returns when the owning store rejects the value. */
export interface FieldCommitResult {
  ok: boolean;
  message?: string;
}

export interface NumberFieldProps {
  label: string;
  /** Null means the row has no value; the field renders N/A with `naReason`. */
  value: number | null;
  unit?: string;
  min: number;
  max: number;
  step: number;
  precision: number;
  integer?: boolean;
  description?: string;
  naReason?: string;
  disabled?: boolean;
  disabledReason?: string;
  /** Hide the range line to keep dense matrices compact. */
  compact?: boolean;
  /** Visually hide the label but keep it as the accessible name. Used by matrix cells. */
  labelHidden?: boolean;
  /** Set to false for read-only or spatial values where a slider adds no information. */
  slider?: boolean;
  /** Optional control rendered in the trailing action column, for example a reset button. */
  action?: ReactNode;
  /** Show the unit at the right edge inside the input instead of in the label row. */
  unitInInput?: boolean;
  /** Drag horizontally on the input to scrub the value; a plain click still edits the text. */
  dragAdjust?: boolean;
  onCommit: (value: number) => FieldCommitResult | void;
}

interface DragState {
  startX: number;
  startValue: number;
  pointerId: number;
  moved: boolean;
  next: number | null;
}

/** Pixels of horizontal travel per parameter step while scrubbing. */
const DRAG_PIXELS_PER_STEP = 4;
/** Movement below this many pixels still counts as a click. */
const DRAG_THRESHOLD_PX = 3;

/**
 * Number input with a synchronized slider. Text edits commit on Enter or blur; the slider
 * commits while dragging. Out-of-range or non-numeric input is rejected with a message.
 */
export function NumberField({
  label,
  value,
  unit,
  min,
  max,
  step,
  precision,
  integer,
  description,
  naReason,
  disabled,
  disabledReason,
  compact,
  labelHidden,
  slider = true,
  action,
  unitInInput,
  dragAdjust,
  onCommit,
}: NumberFieldProps): React.JSX.Element {
  const t = useT();
  const inputId = useId();
  const hintId = inputId + "-hint";
  const errorId = inputId + "-error";
  const rule = { min, max, integer, unit };
  const [draft, setDraft] = useState<string>(() => formatFieldValue(value, precision));
  const [error, setError] = useState<string | null>(null);
  const dragRef = useRef<DragState | null>(null);

  const tipText = [description, disabledReason, naReason]
    .filter((part): part is string => part !== undefined && part.length > 0)
    .join(" ");
  const hint = useFieldHint(tipText);

  useEffect(() => {
    setDraft(formatFieldValue(value, precision));
    setError(null);
  }, [value, precision]);

  const commit = (next: number): boolean => {
    const result = onCommit(next);
    if (result !== undefined && !result.ok) {
      setError(result.message ?? t("ui-number-rejected"));
      return false;
    }
    setError(null);
    return true;
  };

  const commitDraft = (): boolean => {
    const parsed = parseNumberText(draft, rule);
    if (!parsed.ok) {
      setError(parsed.error);
      return false;
    }
    if (!commit(parsed.value)) return false;
    setDraft(formatFieldValue(parsed.value, precision));
    return true;
  };

  const onKeyDown = (event: KeyboardEvent<HTMLInputElement>): void => {
    if (event.key === "Enter") {
      event.preventDefault();
      commitDraft();
      return;
    }
    if (event.key === "Escape") {
      event.preventDefault();
      setDraft(formatFieldValue(value, precision));
      setError(null);
      return;
    }
    if (event.key === "ArrowUp" || event.key === "ArrowDown") {
      event.preventDefault();
      const parsed = parseNumberText(draft, rule);
      const base = parsed.ok ? parsed.value : value ?? min;
      const direction = event.key === "ArrowUp" ? 1 : -1;
      const next = clampNumber(stepValue(base, step, direction, event.shiftKey, precision), min, max);
      setDraft(formatFieldValue(next, precision));
      commit(next);
    }
  };

  const onPointerDown = (event: PointerEvent<HTMLInputElement>): void => {
    if (dragAdjust !== true || disabled === true || value === null) return;
    if (event.pointerType === "touch" || event.button !== 0) return;
    dragRef.current = {
      startX: event.clientX,
      startValue: value,
      pointerId: event.pointerId,
      moved: false,
      next: null,
    };
    hint.hide();
    event.currentTarget.setPointerCapture(event.pointerId);
  };

  const onPointerMove = (event: PointerEvent<HTMLInputElement>): void => {
    const drag = dragRef.current;
    if (drag === null) return;
    const deltaX = event.clientX - drag.startX;
    if (!drag.moved && Math.abs(deltaX) < DRAG_THRESHOLD_PX) return;
    if (!drag.moved) {
      drag.moved = true;
      event.currentTarget.blur();
      window.getSelection()?.removeAllRanges();
    }
    event.preventDefault();
    const steps = Math.round(deltaX / DRAG_PIXELS_PER_STEP);
    const next = clampNumber(roundTo(drag.startValue + steps * step, precision), min, max);
    drag.next = next;
    setDraft(formatFieldValue(next, precision));
    setError(null);
  };

  const finishDrag = (event: PointerEvent<HTMLInputElement>, apply: boolean): void => {
    const drag = dragRef.current;
    dragRef.current = null;
    if (drag === null) return;
    if (event.currentTarget.hasPointerCapture(drag.pointerId)) {
      event.currentTarget.releasePointerCapture(drag.pointerId);
    }
    if (!apply) {
      setDraft(formatFieldValue(value, precision));
      setError(null);
      return;
    }
    if (drag.moved && drag.next !== null) commit(drag.next);
  };

  const describedBy = [hintId, error === null ? null : errorId].filter((part): part is string => part !== null).join(" ");

  const inputElement = (
    <input
      id={inputId}
      className="ctl-field-input num"
      type="text"
      inputMode="decimal"
      autoComplete="off"
      spellCheck={false}
      value={draft}
      disabled={disabled === true}
      aria-describedby={describedBy.length > 0 ? describedBy : undefined}
      aria-invalid={error !== null}
      onChange={(event) => { setDraft(event.target.value); setError(null); }}
      onFocus={() => hint.hide()}
      onBlur={() => { if (!commitDraft()) setDraft(formatFieldValue(value, precision)); }}
      onKeyDown={onKeyDown}
      onPointerDown={onPointerDown}
      onPointerMove={onPointerMove}
      onPointerUp={(event) => finishDrag(event, true)}
      onPointerCancel={(event) => finishDrag(event, false)}
    />
  );

  if (value === null) {
    return (
      <div className="ctl-field ctl-field--na" {...hint.handlers}>
        <div className="ctl-field-label-row">
          <span className="ctl-field-label">{label}</span>
          {unitInInput !== true && unit !== undefined && unit.length > 0 && <span className="ctl-field-unit">{unit}</span>}
        </div>
        <div className="ctl-field-na-box" aria-label={t("ui-number-na-aria", { label })}>
          <span className="ctl-field-na-value">N/A</span>
          {naReason !== undefined && <span className="ctl-field-na-reason">{naReason}</span>}
        </div>
        <span className="ctl-field-range" id={hintId}>{formatRangeHint(rule, step)}</span>
        {hint.portal}
      </div>
    );
  }

  const sliderValue = clampNumber(value, min, max);
  const withUnit = unitInInput === true && unit !== undefined && unit.length > 0;

  return (
    <div className={"ctl-field" + (compact === true ? " ctl-field--compact" : "")} {...hint.handlers}>
      <div className="ctl-field-label-row">
        <label className={"ctl-field-label" + (labelHidden === true ? " sr-only" : "")} htmlFor={inputId}>{label}</label>
        {unitInInput !== true && unit !== undefined && unit.length > 0 && <span className="ctl-field-unit">{unit}</span>}
      </div>
      <div className="ctl-field-input-row">
        {withUnit ? (
          <span className="ctl-field-input-box">
            {inputElement}
            <span className="ctl-field-unit-inline">{unit}</span>
          </span>
        ) : (
          inputElement
        )}
        {slider && (
          <input
            className="ctl-field-slider"
            type="range"
            min={min}
            max={max}
            step={step}
            value={sliderValue}
            disabled={disabled === true}
            aria-label={t("ui-number-slider-aria", { label })}
            onChange={(event) => {
              const next = Number(event.target.value);
              setDraft(formatFieldValue(next, precision));
              commit(next);
            }}
          />
        )}
      </div>
      {action !== undefined && <span className="ctl-field-action">{action}</span>}
      <span className="ctl-field-range" id={hintId}>{formatRangeHint(rule, step)}</span>
      {error !== null && <p className="ctl-field-error" id={errorId} role="alert">{error}</p>}
      {hint.portal}
    </div>
  );
}
