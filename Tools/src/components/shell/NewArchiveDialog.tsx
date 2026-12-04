import { useEffect, useState } from "react";
import { useStudioStore } from "../../state/studioStore";
import { useT } from "../../i18n/react";
import "./NewArchiveDialog.css";

/** Ask for a save decision before File > New discards unsaved changes. */
export function NewArchiveDialog(): React.JSX.Element | null {
  const t = useT();
  const open = useStudioStore((state) => state.ui.newArchivePrompt);
  const dismiss = useStudioStore((state) => state.dismissNewArchivePrompt);
  const [error, setError] = useState<string | null>(null);

  useEffect(() => {
    if (!open) {
      setError(null);
      return;
    }
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key === "Escape") dismiss();
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [open, dismiss]);

  if (!open) return null;

  const saveAndCreate = (): void => {
    const store = useStudioStore.getState();
    const result = store.saveCurrentArchive();
    if (!result.ok) {
      setError(result.message ?? t("menu-file-save-failed"));
      return;
    }
    store.newArchive();
  };

  return (
    <div
      className="dialog-backdrop"
      onPointerDown={(event) => {
        if (event.target === event.currentTarget) dismiss();
      }}
    >
      <div className="dialog new-archive-dialog" role="dialog" aria-modal="true" aria-label={t("archive-new-label")}>
        <div className="dialog__head">
          <div className="dialog__title-group">
            <span className="dialog__eyebrow">{t("archive-new-eyebrow")}</span>
            <h2 className="dialog__title">{t("archive-new-title")}</h2>
          </div>
          <button type="button" className="btn btn--ghost" onClick={dismiss}>{t("common-close")}</button>
        </div>
        <div className="dialog__body">
          <p className="dialog__note">{t("archive-new-prompt")}</p>
          <p className="dialog__note faint">{t("archive-new-discard-note")}</p>
          {error !== null && <p className="new-archive-dialog__error" role="alert">{error}</p>}
          <div className="dialog__actions">
            <button type="button" className="btn" onClick={dismiss}>{t("common-cancel")}</button>
            <button type="button" className="btn btn--danger" onClick={() => useStudioStore.getState().newArchive()}>{t("archive-new-discard")}</button>
            <button type="button" className="btn btn--primary" onClick={saveAndCreate}>{t("archive-new-save")}</button>
          </div>
        </div>
      </div>
    </div>
  );
}
