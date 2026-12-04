import { Component, type ErrorInfo, type ReactNode } from "react";
import { t } from "../../i18n";

interface Props { children: ReactNode }
interface State { message: string | null }

/** Catches render errors so a broken panel never blanks the studio. */
export class ErrorBoundary extends Component<Props, State> {
  override state: State = { message: null };

  static getDerivedStateFromError(error: unknown): State {
    return { message: error instanceof Error ? error.message : String(error) };
  }

  override componentDidCatch(error: Error, info: ErrorInfo): void {
    console.error("Studio render error", error, info.componentStack);
  }

  override render(): ReactNode {
    if (this.state.message !== null) {
      return (
        <div className="crash-state">
          <h2>{t("error-title")}</h2>
          <p>{t("error-body")}</p>
          <pre className="mono">{this.state.message}</pre>
          <button type="button" className="btn btn--primary" onClick={() => window.location.reload()}>
            {t("error-reload")}
          </button>
        </div>
      );
    }
    return this.props.children;
  }
}
