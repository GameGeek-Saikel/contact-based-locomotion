import { useEffect, useId, useMemo, useRef, useState } from "react";
import { useStudioStore } from "../../state/studioStore";
import type { LoadCheckReport } from "../../types/profile";
import type { WritableFileHandle } from "../../core/session/service";
import { profileFileName } from "../../core/session/service";
import { isDemoClip } from "../../core/assets/demoClips";
import { FilterIcon, SearchIcon } from "../timeline/timelineIcons";
import { useT } from "../../i18n/react";
import "./ParameterPanel.css";

export interface ExportsTabProps {
  report: LoadCheckReport;
}

interface Feedback {
  tone: "ok" | "error";
  text: string;
}

interface DirectoryHandle {
  readonly name: string;
  getFileHandle(name: string, options?: { create?: boolean }): Promise<WritableFileHandle>;
}

type DirectoryPicker = (options?: { mode?: "read" | "readwrite"; id?: string }) => Promise<DirectoryHandle>;

/** Folder picker: returns a directory handle without creating a file. */
function directoryPicker(): DirectoryPicker | undefined {
  return (window as unknown as { showDirectoryPicker?: DirectoryPicker }).showDirectoryPicker;
}

/** Strip path separators and a pasted profile extension; the suffix is fixed by the UI. */
function normalizeBaseName(value: string): string {
  return value.trim().replace(/[\\/:*?"<>|]/g, "-").replace(/\.toml$/i, "");
}

/** The export name always carries the built-in profile extension. */
function normalizeExportName(value: string): string {
  const base = normalizeBaseName(value);
  return base.length === 0 ? "" : base + ".toml";
}

/** Export tab: choose animations, edit the output name, choose a folder, and write the file. */
export function ExportsTab({ report }: ExportsTabProps): React.JSX.Element {
  const t = useT();
  const archiveName = useStudioStore((state) => state.archive.name);
  const profile = useStudioStore((state) => state.profile);
  const exportSelection = useStudioStore((state) => state.exportSelection);
  const toggleExportAnimation = useStudioStore((state) => state.toggleExportAnimation);
  const [directory, setDirectory] = useState<DirectoryHandle | null>(null);
  const [nameDraft, setNameDraft] = useState(() => normalizeBaseName(profileFileName(archiveName)));
  const [busy, setBusy] = useState<"export" | "copy" | null>(null);
  const [feedback, setFeedback] = useState<Feedback | null>(null);
  const [query, setQuery] = useState("");
  const [onlyDemo, setOnlyDemo] = useState(true);
  const [onlySelected, setOnlySelected] = useState(false);
  const [filterOpen, setFilterOpen] = useState(false);
  const toolsRef = useRef<HTMLDivElement | null>(null);
  const filterButtonRef = useRef<HTMLButtonElement | null>(null);
  const filterId = useId();
  const [checksOpen, setChecksOpen] = useState(false);
  const closeChecksRef = useRef<HTMLButtonElement | null>(null);

  const demoCount = useMemo(
    () => profile.animations.filter((animation) => isDemoClip(animation.animId)).length,
    [profile.animations],
  );
  const demoFilterActive = onlyDemo && demoCount > 0;
  const filteredAnimations = useMemo(() => {
    const term = query.trim().toLowerCase();
    return profile.animations.filter((animation) => {
      if (demoFilterActive && !isDemoClip(animation.animId)) return false;
      if (onlySelected && !exportSelection.includes(animation.id)) return false;
      return term.length === 0 || animation.animId.toLowerCase().includes(term);
    });
  }, [profile.animations, query, demoFilterActive, onlySelected, exportSelection]);
  const allVisibleSelected = filteredAnimations.length > 0
    && filteredAnimations.every((animation) => exportSelection.includes(animation.id));

  useEffect(() => {
    if (!filterOpen) return;
    const onPointerDown = (event: PointerEvent): void => {
      const target = event.target;
      if (!(target instanceof Node)) return;
      if (toolsRef.current?.contains(target) === true) return;
      setFilterOpen(false);
    };
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key !== "Escape") return;
      setFilterOpen(false);
      filterButtonRef.current?.focus();
    };
    document.addEventListener("pointerdown", onPointerDown);
    document.addEventListener("keydown", onKeyDown);
    return () => {
      document.removeEventListener("pointerdown", onPointerDown);
      document.removeEventListener("keydown", onKeyDown);
    };
  }, [filterOpen]);

  const checkIssues = useMemo(
    () => [...report.errors, ...report.warnings, ...report.infos],
    [report],
  );
  const errorCount = report.errors.length;
  const warningCount = report.warnings.length;
  // Load checks are advisory. Only an empty selection blocks the action; the exported TOML
  // carries the check messages as comments and the CBL loader remains the final authority.
  const exportBlocked = exportSelection.length === 0;
  const blockedReason = exportBlocked ? t("export-blocked-select") : undefined;
  const checkHint = errorCount > 0
    ? t("export-check-hint-errors", { count: errorCount })
    : warningCount > 0
      ? t("export-check-hint-warnings", { count: warningCount })
      : t("export-check-hint-clean");

  useEffect(() => {
    if (!checksOpen) return;
    closeChecksRef.current?.focus();
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key !== "Escape") return;
      setChecksOpen(false);
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [checksOpen]);
  const toggleVisibleSelection = (): void => {
    const store = useStudioStore.getState();
    const visible = new Set(filteredAnimations.map((animation) => animation.id));
    if (allVisibleSelected) {
      store.setExportSelection(exportSelection.filter((id) => !visible.has(id)));
      return;
    }
    const next = [...exportSelection];
    for (const id of visible) {
      if (!next.includes(id)) next.push(id);
    }
    store.setExportSelection(next);
  };

  const writeToHandle = async (handle: WritableFileHandle, label = handle.name): Promise<void> => {
    setBusy("export");
    const result = await useStudioStore.getState().exportProfileToFileHandle(handle);
    setBusy(null);
    if (!result.ok) {
      setFeedback({ tone: "error", text: result.message ?? t("export-failed") });
      return;
    }
    setNameDraft(normalizeBaseName(handle.name));
    setFeedback({
      tone: "ok",
      text: errorCount > 0
        ? t("export-done-issues", { path: label, count: errorCount })
        : t("export-done", { path: label }),
    });
  };

  const chooseDirectory = async (): Promise<DirectoryHandle | null> => {
    const picker = directoryPicker();
    if (picker === undefined) {
      setFeedback({ tone: "error", text: t("export-no-folder-support") });
      return null;
    }
    try {
      const selected = await picker({ mode: "readwrite", id: "cbl-export" });
      setDirectory(selected);
      return selected;
    } catch (error) {
      if ((error as DOMException).name !== "AbortError") {
        setFeedback({ tone: "error", text: t("export-picker-failed") });
      }
      return null;
    }
  };

  const onExportFile = async (): Promise<void> => {
    if (exportBlocked) return;
    const nextName = normalizeExportName(nameDraft);
    if (nextName.length === 0) {
      setFeedback({ tone: "error", text: t("export-name-required") });
      return;
    }
    let target = directory;
    if (target === null) target = await chooseDirectory();
    if (target === null) return;
    try {
      const handle = await target.getFileHandle(nextName, { create: true });
      setNameDraft(normalizeBaseName(nextName));
      await writeToHandle(handle, target.name + "\\" + nextName);
    } catch (error) {
      setFeedback({
        tone: "error",
        text: t("export-write-failed", { reason: error instanceof Error ? error.message : String(error) }),
      });
    }
  };

  const onCopy = async (): Promise<void> => {
    setBusy("copy");
    const result = await useStudioStore.getState().copyProfileToml();
    setBusy(null);
    setFeedback({
      tone: result.ok ? "ok" : "error",
      text: result.ok ? t("export-copied") : result.message ?? t("export-copy-failed"),
    });
  };

  return (
    <div className="pp-tab pp-details pp-exports">
      <div className="pp-export-scope" aria-label={t("export-scope-label")}>
        <div ref={toolsRef} className="pp-export-tools">
          <label className="pp-export-search">
            <span className="pp-export-search-icon" aria-hidden="true">
              <SearchIcon />
            </span>
            <input
              type="search"
              className="pp-export-search-input"
              value={query}
              placeholder={t("export-search-placeholder")}
              aria-label={t("export-search-label")}
              autoComplete="off"
              spellCheck={false}
              onChange={(event) => setQuery(event.target.value)}
            />
          </label>
          <button
            ref={filterButtonRef}
            type="button"
            className="pp-export-filter-btn"
            aria-label={t("export-filter-label")}
            aria-expanded={filterOpen}
            aria-controls={filterOpen ? filterId : undefined}
            title={t("export-filter-title", { visible: filteredAnimations.length, total: profile.animations.length })}
            onClick={() => setFilterOpen((open) => !open)}
          >
            <FilterIcon />
          </button>
          {filterOpen && (
            <div id={filterId} className="pp-export-filter" role="group" aria-label={t("export-filter-group")}>
              <label className="pp-export-filter-option">
                <input
                  type="checkbox"
                  checked={demoFilterActive}
                  disabled={demoCount === 0}
                  onChange={(event) => setOnlyDemo(event.target.checked)}
                />
                {t("export-filter-demo", { count: demoCount })}
              </label>
              <label className="pp-export-filter-option">
                <input
                  type="checkbox"
                  checked={onlySelected}
                  onChange={(event) => setOnlySelected(event.target.checked)}
                />
                {t("export-filter-selected", { count: exportSelection.length })}
              </label>
              <p className="pp-export-filter-summary mono">
                {t("export-filter-summary", { visible: filteredAnimations.length, total: profile.animations.length })}
              </p>
            </div>
          )}
        </div>
        <div className="pp-export-scope-head">
          <span className="pp-export-head-cell pp-export-head-cell--check">
            <input
              type="checkbox"
              className="pp-export-check"
              checked={allVisibleSelected}
              disabled={filteredAnimations.length === 0}
              aria-label={t("export-select-all-label")}
              title={t("export-select-all-hint")}
              onChange={toggleVisibleSelection}
            />
          </span>
          <span className="pp-export-head-cell">{t("export-column-animation")}</span>
          <span className="pp-export-head-cell pp-export-head-cell--meta">{t("export-column-contacts")}</span>
        </div>
        {profile.animations.length === 0 ? (
          <p className="pp-note">{t("export-empty")}</p>
        ) : filteredAnimations.length === 0 ? (
          <p className="pp-note">{t("export-no-match")}</p>
        ) : (
          <ul className="pp-export-list">
            {filteredAnimations.map((animation) => (
              <li key={animation.id}>
                <label className="pp-export-row">
                  <span className="pp-export-cell pp-export-cell--check">
                    <input
                      type="checkbox"
                      className="pp-export-check"
                      checked={exportSelection.includes(animation.id)}
                      onChange={() => toggleExportAnimation(animation.id)}
                    />
                  </span>
                  <span className="pp-export-cell pp-export-name">{animation.animId}</span>
                  <span className="pp-export-cell pp-export-cell--meta mono">{animation.contacts.length}</span>
                </label>
              </li>
            ))}
          </ul>
        )}
      </div>

      {blockedReason !== undefined && (
        <p className="pp-note pp-note--error" role="alert">{blockedReason}</p>
      )}

      <div className="pp-export-footer">
        {exportSelection.length > 0 && (errorCount > 0 || warningCount > 0) && (
          <div className={"pp-export-checkline" + (errorCount > 0 ? " pp-export-checkline--error" : " pp-export-checkline--warn")}>
            <span className="pp-export-checkline__text">
              {errorCount > 0
                ? warningCount > 0
                  ? t("export-checkline-errors-warnings", { errors: errorCount, warnings: warningCount })
                  : t("export-checkline-errors", { count: errorCount })
                : t("export-checkline-warnings", { count: warningCount })}
              <span className="pp-export-checkline__hint">{t("export-checkline-hint")}</span>
            </span>
            <button
              type="button"
              className="pp-link"
              onClick={() => {
                setFilterOpen(false);
                setChecksOpen(true);
              }}
            >
              {t("export-view")}
            </button>
          </div>
        )}
        <div className="pp-export-destination">
          <div className="pp-export-field-row">
            <span className="pp-export-field-label">{t("export-field-name")}</span>
            <span className="pp-export-name-box">
              <input
                className="pp-export-name-input"
                value={nameDraft}
                aria-label={t("export-name-label")}
                autoComplete="off"
                spellCheck={false}
                onChange={(event) => setNameDraft(event.target.value)}
                onBlur={() => setNameDraft(normalizeBaseName(nameDraft))}
              />
              <span className="pp-export-name-suffix">.toml</span>
            </span>
          </div>
          <div className="pp-export-field-row">
            <span className="pp-export-field-label">{t("export-field-path")}</span>
            <button
              type="button"
              className="pp-export-path"
              disabled={exportBlocked || busy !== null}
              title={blockedReason ?? t("export-choose-path")}
              onClick={() => void chooseDirectory()}
            >
              <span className="pp-export-path-value mono">{directory?.name ?? t("export-choose-folder")}</span>
            </button>
          </div>
        </div>
        {feedback !== null && (
          <p className={"pp-export-feedback pp-export-feedback--" + feedback.tone} role="status">
            {feedback.text}
            <button type="button" className="pp-link" onClick={() => setFeedback(null)}>{t("export-dismiss")}</button>
          </p>
        )}
        <div className="pp-export-actions">
          <button
            type="button"
            className="btn pp-action pp-action--accent"
            disabled={exportBlocked || busy !== null}
            title={blockedReason ?? checkHint}
            onClick={() => void onExportFile()}
          >
            {busy === "export" ? t("export-busy") : t("export-action")}
          </button>
          <button
            type="button"
            className="btn pp-action"
            disabled={exportBlocked || busy !== null}
            title={blockedReason ?? t("export-copy-hint")}
            onClick={() => void onCopy()}
          >
            {busy === "copy" ? t("export-copying") : t("export-copy")}
          </button>
        </div>
      </div>

      {checksOpen && (
        <div
          className="dialog-backdrop"
          onPointerDown={(event) => {
            if (event.target === event.currentTarget) setChecksOpen(false);
          }}
        >
          <div className="dialog pp-checks-dialog" role="dialog" aria-modal="true" aria-label={t("export-checks-title")}>
            <div className="dialog__head">
              <div className="dialog__title-group">
                <span className="dialog__eyebrow">{t("export-checks-eyebrow")}</span>
                <h2 className="dialog__title">{t("export-checks-heading")}</h2>
              </div>
              <button
                ref={closeChecksRef}
                type="button"
                className="btn btn--ghost"
                onClick={() => setChecksOpen(false)}
              >
                {t("export-dismiss")}
              </button>
            </div>
            <div className="dialog__body">
              <p className="pp-checks-dialog__intro">
                {t("export-checks-intro", {
                  selected: exportSelection.length,
                  errors: errorCount,
                  warnings: warningCount,
                  infos: report.infos.length,
                })}
              </p>
              <ul className="pp-check-list">
                {checkIssues.map((issue, index) => (
                  <li key={issue.id + ":" + index} className={"pp-check-item pp-check-item--" + issue.severity}>
                    <span className="pp-check-item__badge">
                      {issue.severity === "error"
                        ? t("export-severity-error")
                        : issue.severity === "warning"
                          ? t("export-severity-warning")
                          : t("export-severity-info")}
                    </span>
                    <span className="pp-check-item__text">
                      <span className="pp-check-item__title">{issue.title}</span>
                      <span className="pp-check-item__message">{issue.message}</span>
                    </span>
                  </li>
                ))}
              </ul>
            </div>
          </div>
        </div>
      )}
    </div>
  );
}
