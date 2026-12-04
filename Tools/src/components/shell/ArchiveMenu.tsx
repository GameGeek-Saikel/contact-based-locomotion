import { useEffect, useRef, useState } from "react";
import { useStudioStore } from "../../state/studioStore";
import { formatClockTime, formatDateTime } from "../common/controlsUtils";
import { useT } from "../../i18n/react";
import "./ArchiveMenu.css";

type Feedback = { tone: "ok" | "error"; text: string };

/** Header archive name and the modal archive manager. */
export function ArchiveMenu(): React.JSX.Element {
  const t = useT();
  const archive = useStudioStore((state) => state.archive);
  const persistence = useStudioStore((state) => state.persistence);
  const mode = useStudioStore((state) => state.ui.archiveDialogMode);
  const closeDialog = useStudioStore((state) => state.closeArchiveDialog);
  const [draftName, setDraftName] = useState("");
  const [renamingId, setRenamingId] = useState<string | null>(null);
  const [renameDraft, setRenameDraft] = useState("");
  const [feedback, setFeedback] = useState<Feedback | null>(null);
  const nameInputRef = useRef<HTMLInputElement | null>(null);
  const fileRef = useRef<HTMLInputElement | null>(null);

  useEffect(() => {
    if (mode === null) return;
    setDraftName(useStudioStore.getState().archive.name);
    setRenamingId(null);
    setFeedback(null);
    if (mode === "saveAs") {
      const timer = window.setTimeout(() => {
        nameInputRef.current?.focus();
        nameInputRef.current?.select();
      }, 0);
      return () => window.clearTimeout(timer);
    }
    return undefined;
  }, [mode]);

  useEffect(() => {
    if (mode === null) return;
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key === "Escape") closeDialog();
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [mode, closeDialog]);

  const save = (): void => {
    const result = useStudioStore.getState().saveCurrentArchive();
    setFeedback({ tone: result.ok ? "ok" : "error", text: result.message ?? t(result.ok ? "menu-file-save-ok" : "menu-file-save-failed") });
  };

  const saveAs = (): void => {
    const result = useStudioStore.getState().saveArchiveAs(draftName);
    if (result.ok) {
      closeDialog();
      return;
    }
    setFeedback({ tone: "error", text: result.message ?? t("archive-save-as-failed") });
  };

  const openArchive = (id: string): void => {
    const result = useStudioStore.getState().openArchive(id);
    if (result.ok) {
      closeDialog();
      return;
    }
    setFeedback({ tone: "error", text: result.message ?? t("archive-open-failed") });
  };

  const startRename = (id: string, name: string): void => {
    setRenamingId(id);
    setRenameDraft(name);
  };

  const submitRename = (id: string): void => {
    const result = useStudioStore.getState().renameArchive(id, renameDraft);
    if (result.ok) {
      setRenamingId(null);
      setFeedback({ tone: "ok", text: result.message ?? t("archive-renamed") });
      return;
    }
    setFeedback({ tone: "error", text: result.message ?? t("archive-rename-failed") });
  };

  const removeArchive = (id: string, name: string): void => {
    if (!window.confirm(t("archive-delete-confirm", { name }))) return;
    const result = useStudioStore.getState().deleteArchive(id);
    if (result.ok) setFeedback({ tone: "ok", text: result.message ?? t("archive-deleted") });
    else setFeedback({ tone: "error", text: result.message ?? t("archive-delete-failed") });
  };

  const importFile = async (file: File): Promise<void> => {
    const result = await useStudioStore.getState().importSessionFile(file);
    if (result.ok) {
      closeDialog();
      return;
    }
    setFeedback({ tone: "error", text: result.message ?? t("menu-file-import-session-failed") });
  };

  const exportFile = (): void => {
    useStudioStore.getState().exportArchiveFile();
    setFeedback({ tone: "ok", text: t("archive-exported") });
  };

  const dirty = persistence.dirty;
  const statusText = dirty
    ? t("archive-status-dirty")
    : persistence.savedAt === null
      ? t("archive-status-unsaved")
      : t("archive-status-saved", { time: formatClockTime(persistence.savedAt) });

  return (
    <>
      <span className="archive-name" title={t(dirty ? "archive-title-dirty" : "archive-title", { name: archive.name })}>
        <span className="archive-name__text">{archive.name}</span>
        {dirty && <span className="archive-name__dirty" aria-hidden="true">*</span>}
      </span>

      {mode !== null && (
        <div
          className="dialog-backdrop"
          onPointerDown={(event) => {
            if (event.target === event.currentTarget) closeDialog();
          }}
        >
          <div className="dialog archive-dialog" role="dialog" aria-modal="true" aria-label={t("archive-manager")}>
            <div className="dialog__head">
              <div className="dialog__title-group">
                <span className="dialog__eyebrow">{t("archive-eyebrow")}</span>
                <h2 className="dialog__title">{mode === "saveAs" ? t("archive-save-as-title") : t("archive-manager")}</h2>
              </div>
              <button type="button" className="btn btn--ghost" onClick={closeDialog}>{t("common-close")}</button>
            </div>
            <div className="dialog__body">
              <section className="archive-dialog__current">
                <div className="archive-dialog__current-text">
                  <span className="archive-dialog__label">{t("archive-current-label")}</span>
                  <span className="archive-dialog__name mono">{archive.name}</span>
                  <span className="archive-dialog__status">{statusText}</span>
                </div>
                <button type="button" className="btn btn--primary" onClick={save}>{t("archive-save")}</button>
              </section>

              <div className="archive-menu__field">
                <label className="archive-menu__label" htmlFor="archive-save-as">{t("archive-name-label")}</label>
                <input
                  id="archive-save-as"
                  ref={nameInputRef}
                  className="archive-menu__input"
                  value={draftName}
                  onChange={(event) => setDraftName(event.target.value)}
                  onKeyDown={(event) => {
                    if (event.key === "Enter") {
                      event.preventDefault();
                      saveAs();
                    }
                  }}
                  aria-label={t("archive-new-name-aria")}
                />
                <button type="button" className="btn" onClick={saveAs}>{t("archive-save-as")}</button>
              </div>
              <p className="archive-dialog__hint">{t("archive-name-hint")}</p>

              <div className="archive-menu__file-actions">
                <input
                  ref={fileRef}
                  type="file"
                  accept=".json,application/json"
                  className="sr-only"
                  aria-label={t("archive-file-aria")}
                  onChange={(event) => {
                    const file = event.target.files?.[0];
                    event.target.value = "";
                    if (file !== undefined) void importFile(file);
                  }}
                />
                <button type="button" className="btn" onClick={() => fileRef.current?.click()}>{t("archive-import-file")}</button>
                <button type="button" className="btn" onClick={exportFile}>{t("archive-export-file")}</button>
              </div>

              {feedback !== null && (
                <p className={"archive-menu__feedback archive-menu__feedback--" + feedback.tone} role="status">
                  {feedback.text}
                </p>
              )}

              <section className="archive-menu__list-section" aria-label={t("archive-list-aria")}>
                <div className="archive-menu__list-head">
                  <span>{t("archive-list-title")}</span>
                  <span className="archive-menu__count mono">{archive.entries.length}</span>
                </div>
                {archive.entries.length === 0 ? (
                  <p className="archive-menu__empty">{t("archive-list-empty")}</p>
                ) : (
                  <ul className="archive-menu__list">
                    {archive.entries.map((entry) => {
                      const active = entry.id === archive.id;
                      return (
                        <li key={entry.id} className={"archive-menu__row" + (active ? " archive-menu__row--active" : "")}>
                          {renamingId === entry.id ? (
                            <div className="archive-menu__rename">
                              <input
                                className="archive-menu__input"
                                value={renameDraft}
                                onChange={(event) => setRenameDraft(event.target.value)}
                                onKeyDown={(event) => {
                                  if (event.key === "Enter") {
                                    event.preventDefault();
                                    submitRename(entry.id);
                                  } else if (event.key === "Escape") {
                                    event.preventDefault();
                                    setRenamingId(null);
                                  }
                                }}
                                aria-label={t("archive-rename-aria", { name: entry.name })}
                              />
                              <button type="button" className="archive-menu__mini" onClick={() => submitRename(entry.id)}>{t("archive-confirm")}</button>
                              <button type="button" className="archive-menu__mini" onClick={() => setRenamingId(null)}>{t("common-cancel")}</button>
                            </div>
                          ) : (
                            <>
                              <button
                                type="button"
                                className="archive-menu__open"
                                aria-label={t("archive-open-aria", { name: entry.name })}
                                onClick={() => openArchive(entry.id)}
                              >
                                <span className="archive-menu__name">{entry.name}</span>
                                <span className="archive-menu__meta">
                                  {t("archive-row-meta", {
                                    asset: entry.assetName ?? t("archive-no-asset"),
                                    time: formatDateTime(entry.updatedAt),
                                  })}
                                </span>
                              </button>
                              <button
                                type="button"
                                className="archive-menu__mini"
                                aria-label={t("archive-rename-aria", { name: entry.name })}
                                onClick={() => startRename(entry.id, entry.name)}
                              >
                                {t("archive-rename")}
                              </button>
                              <button
                                type="button"
                                className="archive-menu__mini archive-menu__mini--danger"
                                aria-label={t("archive-delete-aria", { name: entry.name })}
                                onClick={() => removeArchive(entry.id, entry.name)}
                              >
                                {t("archive-delete")}
                              </button>
                            </>
                          )}
                        </li>
                      );
                    })}
                  </ul>
                )}
              </section>
            </div>
          </div>
        </div>
      )}
    </>
  );
}
