import { useEffect, useMemo, useRef, useState } from "react";
import { usePlaybackStore } from "../../state/playbackStore";
import { useStudioStore } from "../../state/studioStore";
import { formatNumber } from "../../lib/format";
import type { AnalysisResult } from "../../types/analysis";
import { getLocale, t as translate } from "../../i18n";
import { useT } from "../../i18n/react";
import { buildChartSeries, indexAtTime, niceAxisMax, seriesMax } from "./chartSeries";
import type { ChartSeries } from "./chartSeries";
import "./DebugPanel.css";

/** Fixed series colors. They mirror the data tokens so the chart and the timeline agree. */
const CHART_COLOR = {
  speed: "#5b9ff0",
  accel: "#f0b23c",
  left: "#35c4d7",
  right: "#f08a3c",
  friction: "#a98bf0",
  grid: "rgba(147, 161, 181, 0.16)",
  axis: "rgba(147, 161, 181, 0.4)",
  text: "#d9e1ec",
  muted: "#93a1b5",
  playhead: "#ffc85c",
  surface: "#0d1219",
} as const;

export type ChartView = "speed" | "accel" | "height" | "friction";

export const CHART_VIEWS: readonly { id: ChartView; label: string }[] = [
  { id: "speed", get label(): string { return translate("metric-view-speed"); } },
  { id: "accel", get label(): string { return translate("metric-view-accel"); } },
  { id: "height", get label(): string { return translate("metric-view-height"); } },
  { id: "friction", get label(): string { return translate("metric-view-friction"); } },
];

const PLOT_LEFT = 34;
const PLOT_RIGHT = 20;
const PLOT_TOP = 50;
const PLOT_BOTTOM = 26;

interface ChartLine {
  values: Float32Array;
  color: string;
  label: string;
}

interface ChartPlot {
  lines: readonly ChartLine[];
  max: number;
  unit: string;
  valueDecimals: number;
}

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

/** Pick the one series page the active view draws. */
function chartPlot(view: ChartView, data: ChartSeries, t: (id: string) => string): ChartPlot {
  switch (view) {
    case "accel": {
      const max = niceAxisMax(seriesMax(data.rootAccel), 1);
      return {
        lines: [{
          values: data.rootAccel,
          color: CHART_COLOR.accel,
          label: t("metric-view-accel"),
        }],
        max,
        unit: "m/s²",
        valueDecimals: 2,
      };
    }
    case "height": {
      const max = niceAxisMax(Math.max(seriesMax(data.footHeight.left), seriesMax(data.footHeight.right)), 0.2);
      return {
        lines: [
          { values: data.footHeight.left, color: CHART_COLOR.left, label: t("metric-series-left-foot") },
          { values: data.footHeight.right, color: CHART_COLOR.right, label: t("metric-series-right-foot") },
        ],
        max,
        unit: "m",
        valueDecimals: 3,
      };
    }
    case "friction": {
      const max = niceAxisMax(seriesMax(data.friction), 0.2);
      return {
        lines: [{ values: data.friction, color: CHART_COLOR.friction, label: t("metric-view-friction") }],
        max,
        unit: "μ",
        valueDecimals: 2,
      };
    }
    case "speed":
    default: {
      const max = niceAxisMax(seriesMax(data.rootSpeed), 1);
      return {
        lines: [{
          values: data.rootSpeed,
          color: CHART_COLOR.speed,
          label: t("metric-view-speed"),
        }],
        max,
        unit: "m/s",
        valueDecimals: 2,
      };
    }
  }
}

/** Choose a readable number of value ticks for the vertical axis. */
function valueTickCount(max: number): number {
  if (!(max > 0)) return 2;
  const raw = max / 5;
  const exponent = Math.floor(Math.log10(raw));
  const base = 10 ** exponent;
  const normalized = raw / base;
  const step = (normalized <= 1 ? 1 : normalized <= 2 ? 2 : normalized <= 5 ? 5 : 10) * base;
  return Math.max(2, Math.min(8, Math.round(max / step)));
}

/** Decimal places that keep tick labels exact and compact. */
function tickDecimals(max: number, count: number): number {
  const step = max / count;
  return Math.max(0, Math.min(3, Math.ceil(-Math.log10(step) - 1e-9)));
}

/**
 * Canvas chart of one analysis series page with a live playhead. The playhead redraws the
 * canvas directly from the playback store, so playback never re-renders the chart panel.
 */
export function MetricChart({ result, view }: { result: AnalysisResult; view: ChartView }): React.JSX.Element {
  const t = useT();
  const locale = getLocale();
  const containerRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const [size, setSize] = useState({ width: 302, height: 280 });
  const profile = useStudioStore((state) => state.profile);
  const activeAnimationId = useStudioStore((state) => state.activeAnimationId);
  const tickRateHz = useStudioStore((state) => state.tuning.tickRateHz);
  const data = useMemo(() => {
    const animation = profile.animations.find((entry) => entry.id === activeAnimationId) ?? null;
    return buildChartSeries(result, {
      animation,
      massKg: profile.character.mass,
      tickRateHz,
    });
  }, [result, profile, activeAnimationId, tickRateHz]);
  const plot = useMemo(() => chartPlot(view, data, t), [view, data, locale]);

  useEffect(() => {
    const element = containerRef.current;
    if (element === null) return;
    const observer = new ResizeObserver((entries) => {
      const entry = entries[0];
      if (entry === undefined) return;
      const width = Math.max(1, Math.round(entry.contentRect.width));
      const height = Math.max(1, Math.round(entry.contentRect.height));
      setSize((previous) => (previous.width === width && previous.height === height ? previous : { width, height }));
    });
    observer.observe(element);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (canvas === null) return;
    const context = canvas.getContext("2d");
    if (context === null) return;

    const draw = (playhead: number): void => {
      const width = Math.max(1, size.width);
      const height = Math.max(1, size.height);
      const dpr = Math.min(2, window.devicePixelRatio > 0 ? window.devicePixelRatio : 1);
      if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
        canvas.width = Math.round(width * dpr);
        canvas.height = Math.round(height * dpr);
      }
      context.setTransform(dpr, 0, 0, dpr, 0, 0);
      context.clearRect(0, 0, width, height);
      context.fillStyle = CHART_COLOR.surface;
      context.fillRect(0, 0, width, height);

      const plotRight = width - PLOT_RIGHT;
      const plotBottom = height - PLOT_BOTTOM;
      const plotWidth = plotRight - PLOT_LEFT;
      const plotHeight = plotBottom - PLOT_TOP;
      if (plotWidth <= 40 || plotHeight <= 40) return;

      const count = data.sampleCount;
      const duration = result.metrics.durationS;
      const currentIndex = indexAtTime(data.times, playhead);

      // In-canvas legend: series names and the values under the playhead, centered above the plot.
      const showValues = width >= 280;
      const legendY = 13;
      const legendGap = 18;
      const labelFont = "600 12px ui-sans-serif, system-ui, sans-serif";
      const valueFont = "600 12px ui-monospace, Consolas, monospace";
      const entries = plot.lines.map((line) => {
        const value = line.values[currentIndex];
        return {
          line,
          valueText: showValues ? formatNumber(value, plot.valueDecimals) + " " + plot.unit : "",
        };
      });
      context.textBaseline = "middle";
      context.textAlign = "left";
      let legendWidth = 0;
      for (const entry of entries) {
        context.font = labelFont;
        legendWidth += 13 + 5 + context.measureText(entry.line.label).width;
        if (showValues) {
          context.font = valueFont;
          legendWidth += 6 + context.measureText(entry.valueText).width;
        }
        legendWidth += legendGap;
      }
      legendWidth -= legendGap;
      let legendX = Math.max(8, (width - legendWidth) / 2);
      for (const entry of entries) {
        context.strokeStyle = entry.line.color;
        context.lineWidth = 3.5;
        context.lineCap = "round";
        context.beginPath();
        context.moveTo(legendX, legendY);
        context.lineTo(legendX + 13, legendY);
        context.stroke();
        legendX += 18;
        context.font = labelFont;
        context.fillStyle = CHART_COLOR.muted;
        context.fillText(entry.line.label, legendX, legendY);
        legendX += context.measureText(entry.line.label).width;
        if (showValues) {
          legendX += 6;
          context.font = valueFont;
          context.fillStyle = CHART_COLOR.text;
          context.fillText(entry.valueText, legendX, legendY);
          legendX += context.measureText(entry.valueText).width + legendGap;
        } else {
          legendX += legendGap;
        }
      }

      if (count < 2 || !(duration > 0)) {
        context.fillStyle = CHART_COLOR.text;
        context.font = "12px ui-sans-serif, system-ui, sans-serif";
        context.textAlign = "center";
        context.fillText(t("metric-no-data"), width / 2, height / 2);
        return;
      }

      const xAt = (index: number): number => PLOT_LEFT + (index / (count - 1)) * plotWidth;
      const xAtTime = (time: number): number => PLOT_LEFT + (clamp(time, 0, duration) / duration) * plotWidth;
      const yAt = (value: number): number => {
        const ratio = plot.max > 0 ? clamp(value / plot.max, 0, 1) : 0;
        return plotBottom - ratio * plotHeight;
      };
      const playX = xAtTime(playhead);

      // The time callout follows the playhead and sits directly above the plot.
      const timeText = formatNumber(playhead, 2) + " s";
      context.font = "600 11px ui-sans-serif, system-ui, sans-serif";
      const chipWidth = context.measureText(timeText).width + 16;
      const chipHeight = 18;
      const chipX = clamp(playX - chipWidth / 2, PLOT_LEFT, plotRight - chipWidth);
      const chipY = PLOT_TOP - chipHeight - 8;
      context.fillStyle = CHART_COLOR.playhead;
      context.beginPath();
      context.roundRect(chipX, chipY, chipWidth, chipHeight, 4);
      context.fill();
      context.beginPath();
      context.moveTo(playX - 3, chipY + chipHeight);
      context.lineTo(playX + 3, chipY + chipHeight);
      context.lineTo(playX, chipY + chipHeight + 4);
      context.closePath();
      context.fill();
      context.fillStyle = "#1b1408";
      context.textAlign = "center";
      context.textBaseline = "middle";
      context.fillText(timeText, chipX + chipWidth / 2, chipY + chipHeight / 2 + 0.5);

      // Horizontal value grid and labels.
      const valueTicks = valueTickCount(plot.max);
      const valueDigits = tickDecimals(plot.max, valueTicks);
      context.font = "10px ui-monospace, Consolas, monospace";
      context.textAlign = "right";
      context.textBaseline = "middle";
      context.lineWidth = 1;
      for (let step = 0; step <= valueTicks; step += 1) {
        const ratio = step / valueTicks;
        const y = Math.round(plotBottom - ratio * plotHeight) + 0.5;
        context.strokeStyle = step === 0 ? CHART_COLOR.axis : CHART_COLOR.grid;
        context.beginPath();
        context.moveTo(PLOT_LEFT, y);
        context.lineTo(plotRight, y);
        context.stroke();
        context.fillStyle = CHART_COLOR.muted;
        context.fillText(formatNumber(plot.max * ratio, valueDigits), PLOT_LEFT - 7, y);
      }
      context.font = "10px ui-sans-serif, system-ui, sans-serif";
      context.fillStyle = CHART_COLOR.muted;
      context.textAlign = "right";
      context.fillText(plot.unit, PLOT_LEFT - 7, PLOT_TOP - 12);

      // Vertical time grid and labels.
      const timeTicks = Math.max(3, Math.min(6, Math.round(plotWidth / 64)));
      context.font = "10px ui-monospace, Consolas, monospace";
      context.textBaseline = "alphabetic";
      for (let step = 0; step <= timeTicks; step += 1) {
        const ratio = step / timeTicks;
        const x = Math.round(PLOT_LEFT + ratio * plotWidth) + 0.5;
        context.strokeStyle = CHART_COLOR.grid;
        context.beginPath();
        context.moveTo(x, PLOT_TOP);
        context.lineTo(x, plotBottom);
        context.stroke();
        context.fillStyle = CHART_COLOR.muted;
        context.textAlign = step === 0 ? "left" : step === timeTicks ? "right" : "center";
        context.fillText(formatNumber((duration * step) / timeTicks, 2), x, plotBottom + 15);
      }
      context.font = "10px ui-sans-serif, system-ui, sans-serif";
      context.fillStyle = CHART_COLOR.muted;
      context.textAlign = "left";
      context.fillText("s", plotRight + 8, plotBottom + 15);

      // Left axis and plot frame.
      context.strokeStyle = CHART_COLOR.axis;
      context.beginPath();
      context.moveTo(PLOT_LEFT + 0.5, PLOT_TOP);
      context.lineTo(PLOT_LEFT + 0.5, plotBottom + 0.5);
      context.stroke();
      context.strokeStyle = "rgba(51, 68, 90, 0.75)";
      context.strokeRect(PLOT_LEFT + 0.5, PLOT_TOP + 0.5, plotWidth - 1, plotHeight - 1);

      // Series lines, clipped to the plot.
      context.save();
      context.beginPath();
      context.rect(PLOT_LEFT, PLOT_TOP, plotWidth, plotHeight);
      context.clip();
      for (const line of plot.lines) {
        context.strokeStyle = line.color;
        context.lineWidth = 2;
        context.lineJoin = "round";
        context.lineCap = "round";
        context.beginPath();
        let started = false;
        for (let index = 0; index < count; index += 1) {
          const value = line.values[index];
          if (value === undefined || !Number.isFinite(value)) { started = false; continue; }
          const x = xAt(index);
          const y = yAt(value);
          if (started) context.lineTo(x, y);
          else { context.moveTo(x, y); started = true; }
        }
        context.stroke();
      }
      context.restore();

      // Playhead and the value dot on every series.
      context.strokeStyle = CHART_COLOR.playhead;
      context.lineWidth = 1.5;
      context.beginPath();
      context.moveTo(playX, PLOT_TOP);
      context.lineTo(playX, plotBottom);
      context.stroke();
      for (const line of plot.lines) {
        const value = line.values[currentIndex];
        if (value === undefined || !Number.isFinite(value)) continue;
        context.beginPath();
        context.arc(playX, yAt(value), 3, 0, Math.PI * 2);
        context.fillStyle = line.color;
        context.fill();
        context.strokeStyle = CHART_COLOR.surface;
        context.lineWidth = 1.5;
        context.stroke();
      }
    };

    draw(usePlaybackStore.getState().time);
    const unsubscribe = usePlaybackStore.subscribe((state, previous) => {
      if (state.time !== previous.time) draw(state.time);
    });
    return unsubscribe;
  }, [data, plot, result, size]);

  const viewLabel = CHART_VIEWS.find((entry) => entry.id === view)?.label ?? t("metric-view-fallback");
  const seriesLabel = plot.lines
    .map((line) => t("metric-series-label", { label: line.label, unit: plot.unit }))
    .join(t("metric-series-separator"));
  const chartLabel = t("metric-chart-label", { view: viewLabel, series: seriesLabel, count: data.sampleCount });

  return (
    <div className="dbg-chart" ref={containerRef}>
      <canvas ref={canvasRef} className="dbg-chart-canvas" role="img" aria-label={chartLabel} />
    </div>
  );
}
