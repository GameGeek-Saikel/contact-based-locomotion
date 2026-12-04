import { useEffect } from "react";
import { useStudioStore } from "../../state/studioStore";
import { useT } from "../../i18n/react";

const LEVEL_CLASS: Record<string, string> = {
  info: "notice--info",
  warn: "notice--warn",
  error: "notice--error",
  success: "notice--success",
};

/** App-level notification stack. Notices auto-dismiss after eight seconds. */
export function NotificationHost(): React.JSX.Element {
  const t = useT();
  const notices = useStudioStore((state) => state.notices);
  const dismiss = useStudioStore((state) => state.dismissNotice);

  useEffect(() => {
    if (notices.length === 0) return;
    const timers = notices.map((notice) =>
      window.setTimeout(() => dismiss(notice.id), 8000),
    );
    return () => {
      for (const timer of timers) window.clearTimeout(timer);
    };
  }, [notices, dismiss]);

  return (
    <div className="notice-host" role="status" aria-live="polite">
      {notices.map((notice) => (
        <div key={notice.id} className={"notice " + (LEVEL_CLASS[notice.level] ?? "notice--info")}>
          <div className="notice-body">
            <p className="notice-message">{notice.message}</p>
            {notice.detail !== undefined && <p className="notice-detail mono">{notice.detail}</p>}
          </div>
          <button
            type="button"
            className="notice-close"
            aria-label={t("notice-dismiss")}
            onClick={() => dismiss(notice.id)}
          >
            ×
          </button>
        </div>
      ))}
    </div>
  );
}
