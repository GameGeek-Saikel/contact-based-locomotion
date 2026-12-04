import { useT } from "../../i18n/react";

/** One banner action button. */
export interface ViewportBannerAction {
  label: string;
  onClick: () => void;
}

/** Props of the transient viewport banner. */
interface ViewportBannerProps {
  level: "info" | "warn" | "error";
  title: string;
  detail?: string;
  action?: ViewportBannerAction;
  /** When set, the banner shows a close button. */
  onDismiss?: () => void;
}

/** Non-blocking banner over the viewport for import errors and asset warnings. */
export function ViewportBanner(props: ViewportBannerProps): React.JSX.Element {
  const t = useT();
  return (
    <div className="viewport-banner" data-level={props.level} role={props.level === "error" ? "alert" : "status"}>
      <span className="viewport-banner-dot" aria-hidden="true" />
      <div className="viewport-banner-body">
        <div className="viewport-banner-title">{props.title}</div>
        {props.detail !== undefined && props.detail.length > 0 && (
          <div className="viewport-banner-detail">{props.detail}</div>
        )}
      </div>
      {props.action !== undefined && (
        <button type="button" className="btn btn--small" onClick={props.action.onClick}>
          {props.action.label}
        </button>
      )}
      {props.onDismiss !== undefined && (
        <button type="button" className="viewport-banner-close" aria-label={t("viewport-banner-dismiss")} onClick={props.onDismiss}>
          ×
        </button>
      )}
    </div>
  );
}
