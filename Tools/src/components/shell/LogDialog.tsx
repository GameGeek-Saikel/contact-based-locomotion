import { useEffect, useId, useMemo, useRef, useState } from "react";
import { useStudioStore } from "../../state/studioStore";
import type { LogCategory, LogLevel } from "../../types/common";
import { EmptyState } from "../common/EmptyState";
import { formatClockTime } from "../common/controlsUtils";
import { FilterIcon, SearchIcon } from "../timeline/timelineIcons";
import { LOG_CATEGORIES, LOG_CATEGORY_LABEL, logLevelLabel } from "../debug-panel/status";
import { useT } from "../../i18n/react";
import "./LogDialog.css";

const LEVELS: readonly LogLevel[] = ["info", "warn", "error", "success"];

/** Run log dialog: every timestamped message with a search field and a filter panel. */
export function LogDialog(): React.JSX.Element | null {
  const t = useT();
  const open = useStudioStore((state) => state.ui.logOpen);
  const close = useStudioStore((state) => state.closeLog);
  const logs = useStudioStore((state) => state.logs);
  const clearLogs = useStudioStore((state) => state.clearLogs);
  const [query, setQuery] = useState("");
  const [hiddenLevels, setHiddenLevels] = useState<ReadonlySet<LogLevel>>(() => new Set());
  const [category, setCategory] = useState<LogCategory | "all">("all");
  const [filterOpen, setFilterOpen] = useState(false);
  const toolsRef = useRef<HTMLDivElement | null>(null);
  const filterButtonRef = useRef<HTMLButtonElement | null>(null);
  const filterId = useId();

  const counts = useMemo(() => {
    const totals: Record<LogLevel, number> = { info: 0, warn: 0, error: 0, success: 0 };
    for (const entry of logs) totals[entry.level] += 1;
    return totals;
  }, [logs]);

  const visible = useMemo(() => {
    const term = query.trim().toLowerCase();
    const filtered = logs.filter((entry) => {
      if (hiddenLevels.has(entry.level)) return false;
      if (category !== "all" && entry.category !== category) return false;
      if (term.length === 0) return true;
      return (
        entry.message.toLowerCase().includes(term) ||
        LOG_CATEGORY_LABEL[entry.category].includes(term) ||
        logLevelLabel(entry.level).includes(term)
      );
    });
    return [...filtered].reverse();
  }, [logs, hiddenLevels, category, query]);

  useEffect(() => {
    if (!open) return;
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key !== "Escape") return;
      if (filterOpen) {
        setFilterOpen(false);
        filterButtonRef.current?.focus();
        return;
      }
      close();
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [open, filterOpen, close]);

  useEffect(() => {
    if (!filterOpen) return;
    const onPointerDown = (event: PointerEvent): void => {
      const target = event.target;
      if (!(target instanceof Node)) return;
      if (toolsRef.current?.contains(target) === true) return;
      setFilterOpen(false);
    };
    document.addEventListener("pointerdown", onPointerDown);
    return () => document.removeEventListener("pointerdown", onPointerDown);
  }, [filterOpen]);

  if (!open) return null;

  const toggleLevel = (level: LogLevel): void => {
    setHiddenLevels((previous) => {
      const next = new Set(previous);
      if (next.has(level)) next.delete(level);
      else next.add(level);
      return next;
    });
  };

  return (
    <div
      className="dialog-backdrop"
      onPointerDown={(event) => {
        if (event.target === event.currentTarget) close();
      }}
    >
      <div className="dialog log-dialog" role="dialog" aria-modal="true" aria-label={t("log-title")}>
        <div className="dialog__head">
          <div className="dialog__title-group">
            <span className="dialog__eyebrow">{t("start-eyebrow")}</span>
            <h2 className="dialog__title">{t("log-title")}</h2>
          </div>
          <button type="button" className="btn btn--ghost" onClick={close}>{t("common-close")}</button>
        </div>

        <div ref={toolsRef} className="log-dialog__toolbar">
          <label className="log-dialog__search">
            <span className="log-dialog__search-icon" aria-hidden="true">
              <SearchIcon />
            </span>
            <input
              type="search"
              className="log-dialog__search-input"
              value={query}
              placeholder={t("log-search-placeholder")}
              aria-label={t("log-search-aria")}
              autoComplete="off"
              spellCheck={false}
              onChange={(event) => setQuery(event.target.value)}
            />
          </label>
          <button
            ref={filterButtonRef}
            type="button"
            className="log-dialog__filter-btn"
            aria-label={t("log-filter-aria")}
            aria-expanded={filterOpen}
            aria-controls={filterOpen ? filterId : undefined}
            title={t("log-filter-title", { visible: visible.length, total: logs.length })}
            onClick={() => setFilterOpen((value) => !value)}
          >
            <FilterIcon />
          </button>
          <button
            type="button"
            className="btn btn--ghost log-dialog__clear"
            disabled={logs.length === 0}
            title={t("log-clear-title")}
            onClick={clearLogs}
          >
            {t("log-clear")}
          </button>
          {filterOpen && (
            <div id={filterId} className="log-dialog__filter" role="group" aria-label={t("log-filter-group")}>
              {LEVELS.map((level) => (
                <label key={level} className="log-dialog__filter-option">
                  <input
                    type="checkbox"
                    checked={!hiddenLevels.has(level)}
                    disabled={counts[level] === 0}
                    onChange={() => toggleLevel(level)}
                  />
                  {t("log-level-count", { level: logLevelLabel(level), count: counts[level] })}
                </label>
              ))}
              <div className="log-dialog__filter-sep" role="separator" />
              <label className="log-dialog__filter-option log-dialog__filter-option--select">
                <span className="log-dialog__filter-label">{t("log-category-label")}</span>
                <select
                  className="ctl-field-select"
                  value={category}
                  aria-label={t("log-category-aria")}
                  onChange={(event) => setCategory(event.target.value as LogCategory | "all")}
                >
                  <option value="all">{t("log-category-all")}</option>
                  {LOG_CATEGORIES.map((entry) => (
                    <option key={entry} value={entry}>{LOG_CATEGORY_LABEL[entry]}</option>
                  ))}
                </select>
              </label>
              <p className="log-dialog__filter-summary mono">
                {t("log-visible-count", { visible: visible.length, total: logs.length })}
              </p>
            </div>
          )}
        </div>
        <div className="log-dialog__scroll">
          <table className="log-dialog__table" aria-label={t("log-title")}>
            <thead>
              <tr>
                <th scope="col">{t("log-column-time")}</th>
                <th scope="col">{t("log-column-level")}</th>
                <th scope="col">{t("log-category-label")}</th>
                <th scope="col">{t("log-column-message")}</th>
              </tr>
            </thead>
            <tbody>
              {visible.length === 0 && (
                <tr>
                  <td colSpan={4} className="log-dialog__empty-cell">
                    <EmptyState
                      compact
                      title={t("log-empty-title")}
                      description={
                        logs.length === 0
                          ? t("log-empty-description")
                          : t("log-empty-filtered")
                      }
                    />
                  </td>
                </tr>
              )}
              {visible.map((entry) => (
                <tr key={entry.id} data-level={entry.level}>
                  <td className="log-dialog__time mono">{formatClockTime(entry.time)}</td>
                  <td className="log-dialog__level">{logLevelLabel(entry.level)}</td>
                  <td className="log-dialog__category">{LOG_CATEGORY_LABEL[entry.category]}</td>
                  <td className="log-dialog__message">{entry.message}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </div>
    </div>
  );
}
