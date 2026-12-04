import { useT } from "../../i18n/react";
import type { ImportError, LoadProgress } from "../../types/asset";

/** Props of the empty viewport state. */
interface ViewportEmptyStateProps {
  error: ImportError | null;
  loading: boolean;
  progress: LoadProgress | null;
  onImport: () => void;
  onRetry: () => void;
  onLoadDemo: () => void;
}

const PHASE_MESSAGE_IDS: Record<LoadProgress["phase"], string> = {
  reading: "viewport-phase-reading",
  parsing: "viewport-phase-parsing",
  preparing: "viewport-phase-preparing",
  done: "viewport-phase-done",
};

/**
 * Empty asset state: drop target, file picker, demo bundle, and the actionable import error.
 * The error keeps the missing dependency list so the designer can add the rest and retry.
 */
export function ViewportEmptyState(props: ViewportEmptyStateProps): React.JSX.Element {
  const t = useT();
  const ratio = props.progress?.ratio ?? 0;
  return (
    <div className="viewport-empty">
      <div className="viewport-empty-card">
        <div className="empty-eyebrow">{t("viewport-empty-eyebrow")}</div>
        <h1 className="empty-title">{t("viewport-empty-title")}</h1>
        <p className="empty-hint">{t("viewport-empty-hint")}</p>
        <ul className="empty-formats" aria-label={t("viewport-empty-formats")}>
          <li>.fbx</li>
          <li>.glb</li>
          <li>{t("viewport-empty-format-gltf")}</li>
          <li>{t("viewport-empty-format-fbx")}</li>
        </ul>
        <div className="empty-actions">
          <button type="button" className="btn btn--primary" onClick={props.onImport} disabled={props.loading}>
            {t("viewport-empty-choose-files")}
          </button>
          <button type="button" className="btn" onClick={props.onLoadDemo} disabled={props.loading}>
            {t("viewport-empty-load-demo")}
          </button>
        </div>
        {props.loading && (
          <div className="empty-progress" role="status">
            <div className="empty-progress-line">
              {props.progress === null
                ? t("viewport-empty-importing")
                : t("viewport-empty-progress", {
                    phase: t(PHASE_MESSAGE_IDS[props.progress.phase]),
                    file: props.progress.file,
                    percent: Math.round(ratio * 100),
                  })}
            </div>
            <div className="empty-progress-track" aria-hidden="true">
              <div className="empty-progress-fill" style={{ width: Math.round(ratio * 100) + "%" }} />
            </div>
          </div>
        )}
        {props.error !== null && (
          <div className="empty-error" role="alert">
            <div className="empty-error-title">
              {t("viewport-empty-import-failed", { message: props.error.message })}
            </div>
            {props.error.detail !== undefined && props.error.detail.length > 0 && (
              <div className="empty-error-detail">{props.error.detail}</div>
            )}
            {props.error.missing !== undefined && props.error.missing.length > 0 && (
              <div className="empty-error-missing">
                <div className="empty-error-subtitle">
                  {t("viewport-empty-missing", { count: props.error.missing.length })}
                </div>
                <ul className="empty-error-list">
                  {props.error.missing.map((missing) => (
                    <li key={missing.name + missing.referencedBy}>
                      <span className="mono">{missing.name}</span>
                      <span className="faint">
                        {t("viewport-empty-missing-detail", {
                          kind: missing.kind,
                          referencedBy: missing.referencedBy,
                        })}
                      </span>
                    </li>
                  ))}
                </ul>
              </div>
            )}
            {props.error.retryable && (
              <button type="button" className="btn btn--accent" onClick={props.onRetry} disabled={props.loading}>
                {t("viewport-empty-retry")}
              </button>
            )}
          </div>
        )}
        <div className="empty-foot">{t("viewport-empty-foot")}</div>
      </div>
    </div>
  );
}
