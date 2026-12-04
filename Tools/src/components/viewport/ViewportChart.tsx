import { useEffect, useId, useState } from "react";
import { useT } from "../../i18n/react";
import { useStudioStore } from "../../state/studioStore";
import { AnalysisChartIcon, ChevronLeftIcon, ChevronRightIcon, ChevronUpIcon } from "../shell/icons";
import { CHART_VIEWS, MetricChart } from "../debug-panel/MetricChart";
import "./ViewportChart.css";

/** Floating analysis chart below the preview toolbar; it morphs into the panel from one button. */
export function ViewportChart(): React.JSX.Element {
  const t = useT();
  const analysis = useStudioStore((state) => state.analysis);
  const clipName = useStudioStore((state) => state.clip.name);
  const [open, setOpen] = useState(false);
  const [viewIndex, setViewIndex] = useState(0);
  const panelId = useId();
  const result = analysis.status === "ready" && analysis.result !== null && analysis.result.clipName === clipName
    ? analysis.result
    : null;
  const expanded = open && result !== null;
  const view = CHART_VIEWS[viewIndex]?.id ?? "speed";
  const viewLabel = CHART_VIEWS[viewIndex]?.label ?? t("chart-root-speed");
  const title = result === null
    ? t("chart-available-after-analysis")
    : expanded
      ? t("chart-collapse")
      : t("chart-expand");

  useEffect(() => {
    if (result === null) setOpen(false);
  }, [result]);

  useEffect(() => {
    if (!expanded) return;
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key === "Escape") setOpen(false);
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [expanded]);

  const stepView = (delta: number): void => {
    setViewIndex((index) => (index + delta + CHART_VIEWS.length) % CHART_VIEWS.length);
  };

  return (
    <div className="viewport-chart" data-expanded={expanded}>
      {expanded ? (
        <div className="viewport-chart__head">
          <span className="viewport-chart__icon" aria-hidden="true"><AnalysisChartIcon /></span>
          <span className="viewport-chart__title">{t("chart-title")}</span>
          <button
            type="button"
            className="viewport-chart__return"
            title={t("chart-collapse")}
            aria-label={t("chart-collapse")}
            onClick={() => setOpen(false)}
          >
            <ChevronUpIcon />
          </button>
        </div>
      ) : (
        <button
          type="button"
          className="viewport-chart__toggle"
          disabled={result === null}
          aria-label={title}
          title={title}
          onClick={() => setOpen(true)}
        >
          <AnalysisChartIcon />
        </button>
      )}
      {expanded && result !== null && (
        <div className="viewport-chart__body" id={panelId}>
          <MetricChart result={result} view={view} />
        </div>
      )}
      {expanded && (
        <div className="viewport-chart__footer">
          <button
            type="button"
            className="viewport-chart__step"
            title={t("chart-previous")}
            aria-label={t("chart-previous")}
            onClick={() => stepView(-1)}
          >
            <ChevronLeftIcon />
          </button>
          <span className="viewport-chart__view-label">{viewLabel}</span>
          <button
            type="button"
            className="viewport-chart__step"
            title={t("chart-next")}
            aria-label={t("chart-next")}
            onClick={() => stepView(1)}
          >
            <ChevronRightIcon />
          </button>
        </div>
      )}
    </div>
  );
}
