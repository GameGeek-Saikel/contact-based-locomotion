import { useEffect, useLayoutEffect, useRef, useState } from "react";
import { computeInitialContactDecals } from "../../core/debug/initialContact";
import { getLocale, t } from "../../i18n";
import { useT } from "../../i18n/react";
import { useStudioStore } from "../../state/studioStore";
import type { AnalysisResult } from "../../types/analysis";
import { DEBUG_PREVIEW_KEYS, DEBUG_PREVIEW_META } from "../../types/debug";
import type { DebugPreviewKey } from "../../types/debug";
import {
  ChevronUpIcon,
  BodyVelocityIcon,
  DebugPreviewOffIcon,
  DebugPreviewPanelIcon,
  DriveImpulseIcon,
  FloorPenetrationIcon,
  FootTrajectoryIcon,
  InitialContactDecalIcon,
  OriginalAnimationIcon,
  SlipTrajectoryIcon,
} from "../shell/icons";
import "./ViewportDebugBar.css";

type AnalysisStatus = "idle" | "running" | "ready" | "expired" | "failed";

/** The colored icon that identifies one debug preview. */
function DebugPreviewIcon({ preview }: { preview: DebugPreviewKey }): React.JSX.Element {
  switch (preview) {
    case "initialContactDecal": return <InitialContactDecalIcon />;
    case "footTrajectory": return <FootTrajectoryIcon />;
    case "slipTrajectory": return <SlipTrajectoryIcon />;
    case "floorPenetration": return <FloorPenetrationIcon />;
    case "driveImpulse": return <DriveImpulseIcon />;
    case "bodyVelocity": return <BodyVelocityIcon />;
    case "originalAnimation": return <OriginalAnimationIcon />;
  }
}

/** Why the preview has nothing to draw, or null when it is available. */
function availabilityNote(
  preview: DebugPreviewKey,
  analysisStatus: AnalysisStatus,
  analysis: AnalysisResult | null,
  hasDecals: boolean,
  hasContacts: boolean,
): string | null {
  if (analysisStatus === "running") return t("viewport-debug-running");
  if (analysisStatus === "expired") return t("viewport-debug-expired");
  if (analysis === null) return t("viewport-debug-needs-analysis");
  if (preview === "initialContactDecal") return hasDecals ? null : t("viewport-debug-no-contact");
  if (preview === "slipTrajectory" || preview === "driveImpulse") {
    return hasContacts ? null : t("viewport-debug-no-contact");
  }
  return null;
}

/** Bottom-right debug preview control; the top row expands the full checkable list in place. */
export function ViewportDebugBar(): React.JSX.Element {
  const t = useT();
  const locale = getLocale();
  const measureRef = useRef<HTMLDivElement | null>(null);
  const [collapsedWidth, setCollapsedWidth] = useState<number | null>(null);
  const previews = useStudioStore((state) => state.ui.debugPreviews);
  const expanded = useStudioStore((state) => state.ui.debugBarExpanded);
  const analysisStatus = useStudioStore((state) => state.analysis.status);
  const analysisResult = useStudioStore((state) => state.analysis.result);
  const clipName = useStudioStore((state) => state.clip.name);
  const analysis = analysisStatus === "ready" && analysisResult !== null && analysisResult.clipName === clipName ? analysisResult : null;
  const hasDecals = computeInitialContactDecals(analysis).length > 0;
  const hasContacts = (analysis?.contacts.length ?? 0) > 0;
  const enabled = DEBUG_PREVIEW_KEYS.filter((key) => previews[key]);
  const enabledKey = enabled.join(",");
  const enabledLabel = enabled
    .map((key) => DEBUG_PREVIEW_META[key].label)
    .join(t("viewport-list-separator"));
  const barTitle = expanded
    ? t("viewport-debug-collapse-hint")
    : enabled.length === 0
      ? t("viewport-debug-closed-hint")
      : t("viewport-debug-enabled-hint", { layers: enabledLabel });
  const enabledNote = enabled
    .map((key) => availabilityNote(key, analysisStatus, analysis, hasDecals, hasContacts))
    .find((entry) => entry !== null) ?? null;
  const note = enabled.length === 0 ? t("viewport-debug-off") : enabledNote;

  // Measure the natural width so the collapsed control hugs the layer text.
  useLayoutEffect(() => {
    const measure = measureRef.current;
    if (measure === null) return;
    // Summary horizontal padding (9 + 7) plus the control border (2).
    const width = Math.ceil(measure.getBoundingClientRect().width) + 18;
    setCollapsedWidth((current) => (current === width ? current : width));
  }, [enabledKey, locale]);

  useEffect(() => {
    if (!expanded) return;
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key === "Escape") useStudioStore.getState().setDebugBarExpanded(false);
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [expanded]);

  /** Enabled layers in the collapsed summary: colored icon and name, no check column. */
  const renderCollapsedItems = (): React.JSX.Element => (
    enabled.length === 0 ? (
      <span className="viewport-debug__off">
        <span className="viewport-debug__bar-icon" aria-hidden="true"><DebugPreviewOffIcon /></span>
        <span className="viewport-debug__bar-label">{t("viewport-debug-off-label")}</span>
      </span>
    ) : (
      <span className="viewport-debug__enabled">
        {enabled.map((key) => (
          <span className="viewport-debug__chip" key={key}>
            <span className="viewport-debug__bar-icon" aria-hidden="true"><DebugPreviewIcon preview={key} /></span>
            <span className="viewport-debug__bar-label">{DEBUG_PREVIEW_META[key].label}</span>
          </span>
        ))}
      </span>
    )
  );

  return (
    <>
      <div
        className="viewport-debug"
        data-expanded={expanded}
        style={
          collapsedWidth === null
            ? undefined
            : ({ "--viewport-debug-collapsed-width": collapsedWidth + "px" } as React.CSSProperties)
        }
      >
        <button
          type="button"
          className="viewport-debug__toggle"
          aria-expanded={expanded}
          aria-controls="viewport-debug-options"
          title={barTitle}
          aria-label={expanded ? t("viewport-debug-expanded-label") : t("viewport-debug-expand-label")}
          onClick={() => useStudioStore.getState().toggleDebugBar()}
        >
          {expanded ? (
            <>
              <span className="viewport-debug__bar-icon" aria-hidden="true"><DebugPreviewPanelIcon /></span>
              <span className="viewport-debug__bar-label">{t("viewport-debug-title")}</span>
            </>
          ) : null}
          <span className="viewport-debug__bar-chevron" aria-hidden="true"><ChevronUpIcon /></span>
        </button>
        <div
          className="viewport-debug__summary"
          data-visible={!expanded}
          aria-hidden={expanded}
          aria-label={t("viewport-debug-enabled-summary")}
        >
          <div className="viewport-debug__summary-inner">{renderCollapsedItems()}</div>
        </div>
        <div
          className="viewport-debug__body"
          id="viewport-debug-options"
          data-visible={expanded}
          aria-hidden={!expanded}
        >
          <div className="viewport-debug__body-inner">
            <div className="viewport-debug__options" role="group" aria-label={t("viewport-debug-options")}>
              {DEBUG_PREVIEW_KEYS.map((key) => {
                const item = DEBUG_PREVIEW_META[key];
                const checked = previews[key];
                const optionNote = availabilityNote(key, analysisStatus, analysis, hasDecals, hasContacts);
                return (
                  <button
                    key={key}
                    type="button"
                    role="checkbox"
                    aria-checked={checked}
                    className="viewport-menu__item"
                    title={optionNote === null ? item.hint : item.hint + " " + optionNote}
                    onClick={() => useStudioStore.getState().toggleDebugPreview(key)}
                  >
                    <span className="viewport-debug__item-icon" aria-hidden="true">
                      <DebugPreviewIcon preview={key} />
                    </span>
                    <span className="viewport-debug__option-label">{item.label}</span>
                    <span className="viewport-menu__check viewport-debug__option-check" aria-hidden="true">
                      {checked ? "✓" : ""}
                    </span>
                  </button>
                );
              })}
            </div>
          </div>
        </div>
        <span className="sr-only" aria-live="polite">{note ?? ""}</span>
      </div>
      <span ref={measureRef} className="viewport-debug__measure-content" aria-hidden="true">
        {renderCollapsedItems()}
      </span>
    </>
  );
}
