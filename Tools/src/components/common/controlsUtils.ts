/** Pure helpers shared by the form controls. Keeping them out of the components makes them testable. */

import { getLocale, t } from "../../i18n";
import { trimDecimal } from "../../lib/format";

/** Numeric domain of one editable field. */
export interface NumberRule {
  min: number;
  max: number;
  integer?: boolean;
  unit?: string;
}

/** Parsed input: either a value ready to commit or the reason it was rejected. */
export type ParsedNumber =
  | { ok: true; value: number }
  | { ok: false; error: string };

/** Format a value for a text input, using the spec precision and without trailing zeros. */
export function formatFieldValue(value: number | null, precision: number): string {
  if (value === null || !Number.isFinite(value)) return "";
  return trimDecimal(value.toFixed(Math.max(0, Math.min(6, precision))));
}

/** Validate raw text against a numeric rule. Returns the parsed value or a message for the user. */
export function parseNumberText(text: string, rule: NumberRule): ParsedNumber {
  const trimmed = text.trim();
  if (trimmed.length === 0) return { ok: false, error: t("ui-number-required") };
  const parsed = Number(trimmed);
  if (!Number.isFinite(parsed)) return { ok: false, error: t("ui-number-finite") };
  if (rule.integer === true && !Number.isInteger(parsed)) {
    return { ok: false, error: t("ui-number-integer") };
  }
  if (parsed < rule.min || parsed > rule.max) {
    const unit = rule.unit !== undefined && rule.unit.length > 0 ? " " + rule.unit : "";
    return { ok: false, error: t("ui-number-range", { min: rule.min, max: rule.max, unit }) };
  }
  return { ok: true, value: parsed };
}

/** Move a value by one step. Shift multiplies the step by ten. */
export function stepValue(
  value: number,
  step: number,
  direction: 1 | -1,
  coarse: boolean,
  precision: number,
): number {
  const delta = (step > 0 ? step : 1) * (coarse ? 10 : 1) * direction;
  const factor = 10 ** Math.max(0, Math.min(6, precision));
  return Math.round((value + delta) * factor) / factor;
}

/** Range and step line shown under a field. */
export function formatRangeHint(rule: NumberRule, step: number): string {
  const unit = rule.unit !== undefined && rule.unit.length > 0 ? " " + rule.unit : "";
  return t("ui-field-range", { min: rule.min, max: rule.max, unit, step });
}

/** Local clock time for a stored ISO timestamp, or an em dash when it cannot be read. */
export function formatClockTime(iso: string | null | undefined): string {
  if (iso === null || iso === undefined || iso.length === 0) return "—";
  const date = new Date(iso);
  if (Number.isNaN(date.getTime())) return "—";
  return date.toLocaleTimeString(getLocale(), { hour12: false });
}

/** Local date and time for an ISO timestamp, used by the export history. */
export function formatDateTime(iso: string | null | undefined): string {
  if (iso === null || iso === undefined || iso.length === 0) return "—";
  const date = new Date(iso);
  if (Number.isNaN(date.getTime())) return "—";
  return date.toLocaleString(getLocale(), { hour12: false });
}

/** Clamp a number into a closed range. */
export function clampNumber(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}
