import { useT } from "../../i18n/react";
import { emitAppEvent } from "../../state/events";
import { ResetAngleIcon, ResetDistanceIcon } from "../shell/icons";

/** Two icon-only camera reset buttons in the preview top-right corner. */
export function ViewportCameraTools({ disabled }: { disabled: boolean }): React.JSX.Element {
  const t = useT();
  return (
    <div className="viewport-camera-tools">
      <button
        type="button"
        className="viewport-tool-btn"
        disabled={disabled}
        title={t("viewport-reset-angle-title")}
        aria-label={t("viewport-reset-angle")}
        onClick={() => emitAppEvent("camera:reset-angle")}
      >
        <ResetAngleIcon />
      </button>
      <button
        type="button"
        className="viewport-tool-btn"
        disabled={disabled}
        title={t("viewport-reset-distance-title")}
        aria-label={t("viewport-reset-distance")}
        onClick={() => emitAppEvent("camera:reset-distance")}
      >
        <ResetDistanceIcon />
      </button>
    </div>
  );
}
