import { useMemo } from "react";
import { useStudioStore } from "../../state/studioStore";
import { usePlaybackStore } from "../../state/playbackStore";
import { REQUIRED_BONE_SLOTS } from "../../types/rig";
import { BONE_SLOT_LABEL } from "../../types/rig";
import type { ClipLoopMode, MetricReadout } from "../../types/analysis";
import { logicalContacts } from "../../core/analysis/loop";
import { formatNumber, formatSeconds, formatUnit } from "../../lib/format";
import { formatClockTime } from "../common/controlsUtils";
import { Collapsible } from "../common/Collapsible";
import { EmptyState } from "../common/EmptyState";
import { ProgressBar } from "../common/ProgressBar";
import { SelectField } from "../common/SelectField";
import { ImportPrompt } from "./ImportPrompt";
import { InspectorValueRow } from "./InspectorRow";
import { confidenceLabel, confidenceTone } from "./status";
import { t as translate } from "../../i18n";
import { useT } from "../../i18n/react";
import "./DebugPanel.css";

interface MetricGroup {
  name: MetricReadout["group"];
  rows: MetricReadout[];
}

function groupReadouts(readouts: readonly MetricReadout[]): MetricGroup[] {
  const groups: MetricGroup[] = [];
  for (const row of readouts) {
    let group = groups.find((entry) => entry.name === row.group);
    if (group === undefined) {
      group = { name: row.group, rows: [] };
      groups.push(group);
    }
    group.rows.push(row);
  }
  return groups;
}

function seekTo(time: number): void {
  const playback = usePlaybackStore.getState();
  playback.pause();
  playback.seek(time);
}

function confidenceHint(reasons: readonly string[], warningCount: number): string {
  const lines: string[] = [];
  if (reasons.length === 0) {
    lines.push(translate("analysis-ui-confidence-no-reasons"));
  } else {
    lines.push(translate("analysis-ui-confidence-sources"));
    for (const reason of reasons) lines.push(translate("analysis-ui-confidence-source-line", { reason }));
  }
  lines.push("");
  lines.push(translate("analysis-ui-confidence-open-log", { count: warningCount }));
  return lines.join("\n");
}

/** Analysis tab: run status, summary, contacts, metrics, and the series chart. */
export function AnalysisTab(): React.JSX.Element {
  const t = useT();
  const asset = useStudioStore((state) => state.asset);
  const clip = useStudioStore((state) => state.clip);
  const analysis = useStudioStore((state) => state.analysis);
  const missingBones = useStudioStore((state) => state.rig.missingBones);
  const clipLoopOverrides = useStudioStore((state) => state.clipLoopOverrides);
  const setLeftTab = useStudioStore((state) => state.setLeftTab);
  const result = analysis.status === "ready" ? analysis.result : null;
  const loopOverride = clip.name === null ? undefined : clipLoopOverrides[clip.name];
  const loopResult = analysis.result !== null && analysis.result.clipName === clip.name ? analysis.result.loop : null;

  const missingRequired = useMemo(
    () => missingBones.filter((slot) => REQUIRED_BONE_SLOTS.includes(slot)),
    [missingBones],
  );
  const missingOptional = useMemo(
    () => missingBones.filter((slot) => !REQUIRED_BONE_SLOTS.includes(slot)),
    [missingBones],
  );
  const contacts = useMemo(() => (result === null ? [] : logicalContacts(result.contacts)), [result]);
  const contactsByFoot = useMemo(
    () => ({
      left: contacts.filter((contact) => contact.foot === "left"),
      right: contacts.filter((contact) => contact.foot === "right"),
    }),
    [contacts],
  );
  const gaitEvents = useMemo(
    () =>
      result === null
        ? []
        : result.events
            .filter((event) => event.kind === "jump-takeoff" || event.kind === "jump-land" || event.kind === "flight")
            .sort((a, b) => a.time - b.time),
    [result],
  );
  const metricGroups = useMemo(() => (result === null ? [] : groupReadouts(result.readouts)), [result]);

  if (asset.meta === null) {
    if (asset.status === "loading") {
      return (
        <div className="dbg-tab">
          <div className="dbg-band">
            <ProgressBar
              value={asset.progress?.ratio ?? 0}
              label={asset.progress === null
                ? t("analysis-ui-loading-asset")
                : t("analysis-ui-loading-file", { file: asset.progress.file })}
              valueText={Math.round((asset.progress?.ratio ?? 0) * 100) + "%"}
              tone="accent"
            />
          </div>
          <p className="dbg-note">{t("analysis-ui-loading-note")}</p>
        </div>
      );
    }
    if (asset.status === "error" && asset.error !== null) {
      return (
        <ImportPrompt
          title={t("analysis-ui-import-failed-title")}
          description={asset.error.message}
          hint={t("analysis-ui-import-failed-hint")}
        />
      );
    }
    return (
      <ImportPrompt
        title={t("analysis-ui-no-asset-title")}
        description={t("analysis-ui-no-asset-description")}
        hint={t("analysis-ui-no-asset-hint")}
      />
    );
  }

  if (asset.meta.clips.length === 0) {
    return (
      <ImportPrompt
        title={t("analysis-ui-no-clips-title")}
        description={t("analysis-ui-no-clips-description")}
        hint={t("analysis-ui-no-clips-hint")}
      />
    );
  }

  if (missingRequired.length > 0) {
    return (
      <EmptyState
        title={t("analysis-ui-missing-bones-title")}
        description={t("analysis-ui-missing-bones-description", {
          bones: missingRequired.map((slot) => BONE_SLOT_LABEL[slot]).join(t("debug-list-separator")),
        })}
        hint={t("analysis-ui-missing-bones-hint")}
      >
        <button type="button" className="btn btn--accent" onClick={() => setLeftTab("settings")}>
          {t("analysis-ui-go-to-settings")}
        </button>
      </EmptyState>
    );
  }

  if (clip.name === null) {
    return (
      <EmptyState
        title={t("analysis-ui-no-clip-title")}
        description={t("analysis-ui-no-clip-description")}
        hint={t("analysis-ui-no-clip-hint")}
      />
    );
  }

  const autoMode = loopResult?.autoMode ?? (clip.loop ? "loop" : "once");
  const autoLabel = autoMode === "loop" ? t("analysis-ui-loop-mode-loop") : t("analysis-ui-loop-mode-once");
  const loopValue = loopOverride ?? "auto";
  const loopHint = loopResult === null
    ? t("analysis-ui-loop-hint-pending")
    : (loopResult.source === "manual"
        ? t("analysis-ui-loop-hint-manual", {
            auto: autoLabel,
            manual: loopResult.mode === "loop" ? t("analysis-ui-loop-mode-loop") : t("analysis-ui-loop-mode-once"),
          })
        : t("analysis-ui-loop-hint-auto", { auto: autoLabel, confidence: confidenceLabel(loopResult.confidence) })) +
      "\n" + loopResult.reason +
      (loopResult.evidence.length > 0
        ? "\n\n" + t("analysis-ui-loop-evidence") + "\n· " + loopResult.evidence.join("\n· ")
        : "");

  return (
    <div className="dbg-tab">
      {analysis.status === "running" && analysis.progress !== null && (
        <div className="dbg-band">
          <ProgressBar
            value={analysis.progress.ratio}
            label={analysis.progress.message}
            valueText={Math.round(analysis.progress.ratio * 100) + "%"}
            tone="info"
            limit={1}
          />
        </div>
      )}
      {analysis.status === "expired" && (
        <p className="dbg-note dbg-note--warn">{t("analysis-ui-expired")}</p>
      )}
      {analysis.status === "failed" && analysis.error !== null && (
        <p className="dbg-note dbg-note--error">{analysis.error}</p>
      )}
      {result !== null && result.status !== "ok" && result.statusReason !== undefined && (
        <p className="dbg-note dbg-note--warn">{result.statusReason}</p>
      )}
      {analysis.status === "idle" && <p className="dbg-note">{t("analysis-ui-idle")}</p>}

      {result !== null && analysis.status === "ready" && (
        <>
          <Collapsible title={t("analysis-ui-summary-title")} storageKey="dbg-analysis-summary" info={t("analysis-ui-summary-info")}>
            <InspectorValueRow
              label={t("analysis-ui-confidence-label")}
              value={confidenceLabel(result.confidence.level)}
              hint={confidenceHint(result.confidence.reasons, result.warnings.length)}
              mono={false}
              tone={confidenceTone(result.confidence.level)}
              onClick={() => useStudioStore.getState().openLog()}
            />
            <InspectorValueRow
              label={t("analysis-ui-clip-label")}
              value={clip.name}
              hint={t("analysis-ui-clip-hint")}
            />
            <SelectField
              label={t("analysis-ui-loop-type-label")}
              value={loopValue}
              options={[
                { value: "auto", label: t("analysis-ui-loop-mode-auto") },
                { value: "loop", label: t("analysis-ui-loop-mode-loop") },
                { value: "once", label: t("analysis-ui-loop-mode-once") },
              ]}
              onChange={(value) =>
                useStudioStore.getState().setClipLoopOverride(value === "auto" ? "auto" : (value as ClipLoopMode))
              }
              description={loopHint}
              compact
              className="dbg-value-row"
            />
            <InspectorValueRow
              label={t("analysis-ui-duration-label")}
              value={formatSeconds(clip.duration, 2)}
              hint={t("analysis-ui-duration-hint")}
            />
            <InspectorValueRow
              label={t("analysis-ui-sample-count-label")}
              value={result.metrics.sampleCount}
              hint={t("analysis-ui-sample-count-hint")}
            />
            <InspectorValueRow
              label={t("analysis-ui-effective-rate-label")}
              value={formatUnit(result.metrics.effectiveSampleRateHz, "Hz", 2)}
              hint={t("analysis-ui-effective-rate-hint")}
            />
            <InspectorValueRow
              label={t("analysis-ui-timings-label")}
              value={formatNumber(result.timings.samplingMs, 0) + " / " + formatNumber(result.timings.processingMs, 0) + " ms"}
              hint={t("analysis-ui-timings-hint")}
            />
            <InspectorValueRow
              label={t("analysis-ui-total-time-label")}
              value={result.timings.usedWorker
                ? t("analysis-ui-total-time-worker", { time: formatNumber(result.timings.totalMs, 0) })
                : t("analysis-ui-total-time-main", { time: formatNumber(result.timings.totalMs, 0) })}
              hint={t("analysis-ui-total-time-hint")}
            />
            <InspectorValueRow
              label={t("analysis-ui-ground-label")}
              value={t("analysis-ui-ground-value")}
              hint={t("analysis-ui-ground-hint")}
            />
            <InspectorValueRow
              label={t("analysis-ui-sole-probe-label")}
              value={t("analysis-ui-sole-probe-value")}
              hint={t("analysis-ui-sole-probe-hint")}
            />
            <InspectorValueRow
              label="Root Motion"
              value={result.rootMotionDetected === "root-motion" ? t("analysis-ui-root-motion-detected") : t("analysis-ui-in-place")}
              hint={t("analysis-ui-root-motion-hint")}
              mono={false}
            />
            <InspectorValueRow
              label={t("analysis-ui-started-at-label")}
              value={analysis.startedAt === null ? "—" : formatClockTime(new Date(analysis.startedAt).toISOString())}
              hint={t("analysis-ui-started-at-hint")}
            />
            <InspectorValueRow
              label={t("analysis-ui-algorithm-version-label")}
              value={result.algorithmVersion}
              hint={t("analysis-ui-algorithm-version-hint")}
            />
            <InspectorValueRow
              label={t("analysis-ui-settings-hash-label")}
              value={result.settingsHash.slice(0, 16)}
              hint={t("analysis-ui-settings-hash-hint")}
            />
            {missingOptional.length > 0 && (
              <InspectorValueRow
                label={t("analysis-ui-optional-bones-label")}
                value={t("analysis-ui-optional-bones-value", { count: missingOptional.length })}
                hint={t("analysis-ui-optional-bones-hint", {
                  bones: missingOptional.map((slot) => BONE_SLOT_LABEL[slot]).join(t("debug-list-separator")),
                })}
                mono={false}
              />
            )}
          </Collapsible>

          <Collapsible title={t("analysis-ui-contacts-title")} storageKey="dbg-analysis-contacts" info={t("analysis-ui-contacts-info")}>
            {contacts.length === 0 ? (
              <InspectorValueRow
                label={t("analysis-ui-contact-interval-label")}
                value={t("analysis-ui-not-detected")}
                hint={t("analysis-ui-contact-none-hint")}
                mono={false}
              />
            ) : (
              (["left", "right"] as const).map((foot) => (
                <Collapsible
                  key={foot}
                  className={"dbg-nested-group dbg-nested-group--" + foot}
                  title={foot === "left" ? t("analysis-ui-foot-left") : t("analysis-ui-foot-right")}
                  storageKey={"dbg-contact-" + foot}
                >
                  {contactsByFoot[foot].length === 0 ? (
                    <InspectorValueRow
                      label={t("analysis-ui-contact-interval-label")}
                      value={t("analysis-ui-not-detected")}
                      hint={t("analysis-ui-contact-none-foot-hint")}
                      mono={false}
                    />
                  ) : (
                    contactsByFoot[foot].map((contact) => {
                      // Show the real touchdown-to-lift-off spans in clip time. A wrapped stance is
                      // two visible fragments at the end and the start of the clip, not one range
                      // that runs past the clip length.
                      const span = contact.fragments
                        .map((fragment) => formatSeconds(fragment.startTime, 2) + "–" + formatSeconds(fragment.endTime, 2))
                        .join(" + ");
                      const wrapHint = contact.wrapped
                        ? t("analysis-ui-contact-wrapped-hint")
                        : "";
                      return (
                        <InspectorValueRow
                          key={contact.foot + "-" + contact.anchor.startIndex}
                          label={(
                            <span className="ctl-field-label mono">
                              {span}
                            </span>
                          )}
                          value={formatNumber(contact.durationS, 2) + " s"}
                          hint={
                            t("analysis-ui-contact-hint", {
                              start: formatSeconds(contact.anchor.startTime, 3),
                              height: formatNumber(contact.anchor.meanHeightM, 3),
                              slip: formatNumber(contact.anchor.slipDistanceM, 3),
                            }) +
                            (wrapHint.length > 0 ? " " + wrapHint : "")
                          }
                          onClick={() => seekTo(contact.anchor.startTime)}
                        />
                      );
                    })
                  )}
                </Collapsible>
              ))
            )}
          </Collapsible>

          <Collapsible title={t("analysis-ui-gait-title")} storageKey="dbg-analysis-gait" info={t("analysis-ui-gait-info")}>
            {gaitEvents.length === 0 ? (
              <InspectorValueRow
                label={t("analysis-ui-event-label")}
                value="—"
                hint={t("analysis-ui-gait-none-hint")}
                mono={false}
              />
            ) : (
              <>
                {gaitEvents.slice(0, 24).map((event, index) => (
                  <InspectorValueRow
                    key={event.kind + "-" + index}
                    label={<span className="ctl-field-label mono">{formatSeconds(event.time, 2)}</span>}
                    value={event.label}
                    hint={t("analysis-ui-seek-hint", { time: formatSeconds(event.time, 3) })}
                    onClick={() => seekTo(event.time)}
                  />
                ))}
                {gaitEvents.length > 24 && (
                  <InspectorValueRow
                    label={t("analysis-ui-remaining-events")}
                    value={t("analysis-ui-remaining-events-value", { count: gaitEvents.length - 24 })}
                    hint={t("analysis-ui-remaining-events-hint")}
                    mono={false}
                  />
                )}
              </>
            )}
          </Collapsible>

          <Collapsible title={t("analysis-ui-metrics-title")} storageKey="dbg-analysis-metrics" info={t("analysis-ui-metrics-info")}>
            {metricGroups.map((group) => (
              <Collapsible
                key={group.name}
                className="dbg-nested-group"
                title={group.name}
                storageKey={"dbg-metric-" + group.name}
              >
                {group.rows.map((row) => (
                  <InspectorValueRow
                    key={row.id}
                    label={row.label}
                    value={row.display}
                    hint={row.note === undefined ? row.definition : row.definition + " " + row.note}
                  />
                ))}
              </Collapsible>
            ))}
          </Collapsible>

        </>
      )}
    </div>
  );
}
