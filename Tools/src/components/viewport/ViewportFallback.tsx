import { useT } from "../../i18n/react";

/** Props of the WebGL fallback. */
interface ViewportFallbackProps {
  message: string;
}

/** Explicit degraded state when WebGL 2 is unavailable or the context was lost. */
export function ViewportFallback(props: ViewportFallbackProps): React.JSX.Element {
  const t = useT();
  return (
    <div className="viewport-fallback" role="alert">
      <h2 className="viewport-fallback-title">{t("viewport-fallback-title")}</h2>
      <p className="viewport-fallback-body">{props.message}</p>
      <ul className="viewport-fallback-list">
        <li>{t("viewport-fallback-browser")}</li>
        <li>{t("viewport-fallback-tools")}</li>
        <li>{t("viewport-fallback-refresh")}</li>
      </ul>
    </div>
  );
}
