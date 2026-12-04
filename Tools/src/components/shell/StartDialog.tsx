import { useRef, useState } from "react";
import { loadDemoAssets } from "../../core/assets/demoAssets";
import { importAssetFiles } from "../../core/assets/importFlow";
import { useStudioStore } from "../../state/studioStore";
import { useT } from "../../i18n/react";
import { LanguageMenu } from "./LanguageMenu";
import "./StartDialog.css";

const ACCEPT = ".fbx,.glb,.gltf,.bin,.png,.jpg,.jpeg,.webp,.ktx2,.ktx,.json";

/** First-run choice: load the repository demo bundle or import an animation by hand. */
export function StartDialog(): React.JSX.Element | null {
  const t = useT();
  const status = useStudioStore((state) => state.asset.status);
  const [dismissed, setDismissed] = useState(false);
  const [busy, setBusy] = useState(false);
  const inputRef = useRef<HTMLInputElement | null>(null);

  if (status !== "empty" || dismissed) return null;

  const onDemo = async (): Promise<void> => {
    setBusy(true);
    try {
      await loadDemoAssets();
    } finally {
      setBusy(false);
    }
  };

  const onFiles = async (files: FileList | null): Promise<void> => {
    if (files === null || files.length === 0) return;
    setBusy(true);
    try {
      await importAssetFiles(Array.from(files));
    } finally {
      setBusy(false);
      if (inputRef.current !== null) inputRef.current.value = "";
    }
  };

  return (
    <div className="start-dialog" role="dialog" aria-modal="true" aria-label={t("start-dialog-label")}>
      <div className="start-dialog-card">
        <div className="start-dialog-top">
          <div className="start-dialog-eyebrow">{t("start-eyebrow")}</div>
          <LanguageMenu variant="card" />
        </div>
        <h1 className="start-dialog-title">{t("start-title")}</h1>
        <p className="start-dialog-body">
          {t("start-body-lead")} <code>onset</code>{t("start-body-separator")}
          <code>impulse</code>{t("start-body-separator")}
          <code>curve</code>{t("start-body-tail")}
        </p>
        <input
          ref={inputRef}
          type="file"
          className="sr-only"
          accept={ACCEPT}
          multiple
          aria-label={t("start-file-label")}
          onChange={(event) => void onFiles(event.target.files)}
        />
        <div className="start-dialog-actions">
          <button type="button" className="btn btn--primary" disabled={busy} onClick={() => void onDemo()}>
            {busy ? t("start-loading") : t("start-load-demo")}
          </button>
          <button type="button" className="btn" disabled={busy} onClick={() => inputRef.current?.click()}>
            {t("start-import")}
          </button>
          <button type="button" className="btn btn--ghost" disabled={busy} onClick={() => setDismissed(true)}>
            {t("start-skip")}
          </button>
        </div>
        <p className="start-dialog-hint">
          {t("start-hint-lead")}<code>Demo/Assets</code>{t("start-hint-middle")}<code>_RM</code>{t("start-hint-tail")}
        </p>
      </div>
    </div>
  );
}