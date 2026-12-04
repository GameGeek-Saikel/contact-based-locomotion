/** Display mappings for logs and confidence levels. */

import type { LogCategory, LogLevel } from "../../types/common";
import { t } from "../../i18n";

export function confidenceLabel(level: "high" | "medium" | "low"): string {
  switch (level) {
    case "high": return t("debug-confidence-high");
    case "medium": return t("debug-confidence-medium");
    default: return t("debug-confidence-low");
  }
}

export function confidenceTone(level: "high" | "medium" | "low"): "success" | "warn" | "error" {
  if (level === "high") return "success";
  if (level === "medium") return "warn";
  return "error";
}

export function logLevelLabel(level: LogLevel): string {
  switch (level) {
    case "error": return t("debug-log-level-error");
    case "warn": return t("debug-log-level-warn");
    case "success": return t("debug-log-level-success");
    default: return t("debug-log-level-info");
  }
}

/** Log category labels. Getters keep the module table locale-aware without freezing it at import. */
export const LOG_CATEGORY_LABEL: Record<LogCategory, string> = {
  get asset(): string { return t("debug-log-category-asset"); },
  get analysis(): string { return t("debug-log-category-analysis"); },
  get settings(): string { return t("debug-log-category-settings"); },
  get export(): string { return t("debug-log-category-export"); },
  get persistence(): string { return t("debug-log-category-persistence"); },
  get app(): string { return t("debug-log-category-app"); },
};

/** Log category order used by the filter. */
export const LOG_CATEGORIES: readonly LogCategory[] = [
  "asset",
  "analysis",
  "settings",
  "export",
  "persistence",
  "app",
];
