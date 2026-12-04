import { useEffect } from "react";
import { useStudioStore } from "../../state/studioStore";
import { useT } from "../../i18n/react";
import "./HelpDialog.css";

type HelpSection = "shortcuts" | "guide" | "about";

/** Tab order plus the message that labels each tab. */
const TABS: ReadonlyArray<{ id: HelpSection; labelId: string }> = [
  { id: "shortcuts", labelId: "help-tab-shortcuts" },
  { id: "guide", labelId: "help-tab-guide" },
  { id: "about", labelId: "help-tab-about" },
];

interface ShortcutRow {
  /** Literal key names and symbols. A translatable key name uses `keyId` instead. */
  key: string;
  keyId?: string;
  actionId: string;
}

const SHORTCUTS: readonly ShortcutRow[] = [
  { key: "", keyId: "help-key-space", actionId: "help-shortcut-play" },
  { key: "← / →", actionId: "help-shortcut-step" },
  { key: "Shift + ← / →", actionId: "help-shortcut-jump" },
  { key: "Home / End", actionId: "help-shortcut-ends" },
  { key: "A / D", actionId: "help-shortcut-clips" },
  { key: "R", actionId: "help-shortcut-reset-angle" },
  { key: "F", actionId: "help-shortcut-reset-distance" },
  { key: "Ctrl + N", actionId: "help-shortcut-new" },
  { key: "Ctrl + O", actionId: "help-shortcut-open" },
  { key: "Ctrl + S", actionId: "help-shortcut-save" },
  { key: "Ctrl + E", actionId: "help-shortcut-export" },
];

/** Offline help dialog: shortcuts, usage guide, and version information. */
export function HelpDialog(): React.JSX.Element | null {
  const t = useT();
  const section = useStudioStore((state) => state.ui.helpSection);
  const close = useStudioStore((state) => state.closeHelp);
  const open = useStudioStore((state) => state.openHelp);

  useEffect(() => {
    if (section === null) return;
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key === "Escape") close();
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [section, close]);

  if (section === null) return null;

  return (
    <div
      className="dialog-backdrop"
      onPointerDown={(event) => {
        if (event.target === event.currentTarget) close();
      }}
    >
      <div className="dialog help-dialog" role="dialog" aria-modal="true" aria-label={t("help-title")}>
        <div className="dialog__head">
          <div className="dialog__title-group">
            <span className="dialog__eyebrow">{t("start-eyebrow")}</span>
            <h2 className="dialog__title">{t("help-title")}</h2>
          </div>
          <button type="button" className="btn btn--ghost" onClick={close}>{t("common-close")}</button>
        </div>
        <div className="help-dialog__tabs" role="tablist" aria-label={t("help-tabs-aria")}>
          {TABS.map((tab) => (
            <button
              key={tab.id}
              type="button"
              role="tab"
              aria-selected={section === tab.id}
              className={"help-dialog__tab" + (section === tab.id ? " help-dialog__tab--active" : "")}
              onClick={() => open(tab.id)}
            >
              {t(tab.labelId)}
            </button>
          ))}
        </div>
        <div className="dialog__body">
          {section === "shortcuts" && (
            <table className="help-dialog__keys">
              <thead>
                <tr><th scope="col">{t("help-column-keys")}</th><th scope="col">{t("help-column-action")}</th></tr>
              </thead>
              <tbody>
                {SHORTCUTS.map((row) => (
                  <tr key={row.keyId ?? row.key}>
                    <th scope="row" className="mono">{row.keyId === undefined ? row.key : t(row.keyId)}</th>
                    <td>{t(row.actionId)}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          )}
          {section === "guide" && (
            <div className="help-dialog__guide">
              <section>
                <h3>{t("help-guide-assets-title")}</h3>
                <p>{t("help-guide-assets-body")}</p>
              </section>
              <section>
                <h3>{t("help-guide-inspect-title")}</h3>
                <p>{t("help-guide-inspect-body")}</p>
                <p>{t("help-guide-preview-body")}</p>
              </section>
              <section>
                <h3>{t("help-guide-parameters-title")}</h3>
                <p>{t("help-guide-parameters-body")}</p>
              </section>
              <section>
                <h3>{t("help-guide-save-title")}</h3>
                <p>{t("help-guide-save-body")}</p>
              </section>
            </div>
          )}
          {section === "about" && (
            <div className="help-dialog__about">
              <p>{t("help-about-version", { version: __APP_VERSION__ })}</p>
              <p>{t("help-about-privacy")}</p>
            </div>
          )}
        </div>
      </div>
    </div>
  );
}
