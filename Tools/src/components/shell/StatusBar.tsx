import { useStudioStore } from "../../state/studioStore";
import { useT } from "../../i18n/react";

/** Bottom status strip: local save state and the app version. */
export function StatusBar(): React.JSX.Element {
  const t = useT();
  const persistence = useStudioStore((state) => state.persistence);
  const archiveName = useStudioStore((state) => state.archive.name);
  const dirty = persistence.dirty;
  const saved = persistence.savedAt !== null;
  const state = dirty ? "saving" : saved ? "saved" : "ready";
  const text = dirty ? t("status-saving") : saved ? t("status-saved") : t("status-ready");
  const title = dirty
    ? t("status-title-saving")
    : saved
      ? t("status-title-saved", { name: archiveName })
      : t("status-title-ready");

  return (
    <footer className="statusbar">
      <span className="status-item status-save" data-state={state} title={title}>
        {text}
      </span>
      <span className="status-spacer" />
      <span className="status-item faint mono" title={t("status-version-title")}>
        v{__APP_VERSION__}
      </span>
    </footer>
  );
}
