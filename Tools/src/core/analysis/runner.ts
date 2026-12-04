import { assetRuntime } from "../runtime/assetRuntime";
import { useStudioStore } from "../../state/studioStore";
import { analyzeClip } from "./index";
import type { AnalyzeInput } from "./api";
import { BONE_SLOT_LABEL, REQUIRED_BONE_SLOTS } from "../../types/rig";
import { t } from "../../i18n";
import { findDemoClip } from "../assets/demoClips";

let timer: number | null = null;
let controller: AbortController | null = null;

const DEBOUNCE_MS = 260;

function summarizeMissingBones(): string[] {
  const state = useStudioStore.getState();
  return REQUIRED_BONE_SLOTS
    .filter((slot) => state.rig.mapping[slot].bone === null)
    .map((slot) => BONE_SLOT_LABEL[slot]);
}

async function run(): Promise<void> {
  const state = useStudioStore.getState();
  const asset = assetRuntime.asset;
  if (asset === null || state.clip.name === null) return;
  if (assetRuntime.revision === 0) return;

  const missing = summarizeMissingBones();
  const nextId = state.analysis.requestId + 1;
  if (missing.length > 0) {
    state.analysisStarted(nextId);
    state.analysisFailed(nextId, t("analysis-run-missing-bones-failure", { bones: missing.join(t("analysis-list-separator")) }));
    state.log("warn", "analysis", t("analysis-run-missing-bones-log", { bones: missing.join(t("analysis-list-separator")) }));
    return;
  }

  const mapping = state.rig.mapping;
  const input: AnalyzeInput = {
    root: asset.root,
    clips: asset.clips,
    clipName: state.clip.name,
    clipRole: state.clip.role,
    // Only authored demo metadata is a weak hint. The stored result must not bias the next run.
    clipLoop: findDemoClip(state.clip.name)?.loop ?? null,
    loopOverride: state.clipLoopOverrides[state.clip.name] ?? null,
    boneNames: {
      root: mapping.root.bone,
      hips: mapping.hips.bone,
      leftFoot: mapping.leftFoot.bone,
      rightFoot: mapping.rightFoot.bone,
      leftToe: mapping.leftToe.bone,
      rightToe: mapping.rightToe.bone,
    },
    sole: state.rig.sole,
    settings: state.settings,
    tuning: state.tuning,
    mass: state.profile.character.mass,
    contactOffsets: { left: state.design.foot.leftContactOffsetM, right: state.design.foot.rightContactOffsetM },
    unitScale: asset.meta.appliedUnitScale,
    sourceUpAxis: asset.meta.sourceUpAxis,
    onProgress: (progress) => useStudioStore.getState().analysisProgressUpdate(progress),
    signal: new AbortController().signal,
  };

  controller?.abort();
  controller = new AbortController();
  input.signal = controller.signal;
  const activeController = controller;
  useStudioStore.getState().analysisStarted(nextId);

  try {
    const result = await analyzeClip(input);
    if (activeController.signal.aborted) return;
    const store = useStudioStore.getState();
    store.analysisSucceeded(nextId, result);
    const counts = { error: 0, warn: 0, info: 0 };
    for (const warning of result.warnings) counts[warning.severity] += 1;
    const confidence = t(
      result.confidence.level === "high"
        ? "analysis-run-confidence-high"
        : result.confidence.level === "medium"
          ? "analysis-run-confidence-medium"
          : "analysis-run-confidence-low",
    );
    const warningSummary = result.warnings.length === 0
      ? t("analysis-run-no-warnings")
      : t("analysis-run-warning-summary", {
          total: result.warnings.length,
          errors: counts.error,
          warnings: counts.warn,
          info: counts.info,
        });
    store.log("success", "analysis", t("analysis-run-done", {
      clip: result.clipName,
      samples: result.metrics.sampleCount,
      confidence,
      warnings: warningSummary,
    }));
    for (const warning of result.warnings) {
      const level = warning.severity === "error" ? "error" : warning.severity === "warn" ? "warn" : "info";
      store.log(
        level,
        "analysis",
        warning.detail === undefined
          ? t("analysis-run-warning-plain", { code: warning.code, message: warning.message })
          : t("analysis-run-warning-detail", {
              code: warning.code,
              message: warning.message,
              detail: warning.detail,
            }),
      );
    }
  } catch (error) {
    if (activeController.signal.aborted) return;
    const message = error instanceof Error ? error.message : String(error);
    useStudioStore.getState().analysisFailed(nextId, message);
    useStudioStore.getState().log("error", "analysis", t("analysis-run-failed", { message }));
  }
}

/** Debounced analysis trigger. Safe to call on every relevant state change. */
export function scheduleAnalysis(): void {
  if (timer !== null) window.clearTimeout(timer);
  timer = window.setTimeout(() => {
    timer = null;
    void run();
  }, DEBOUNCE_MS);
}

/** Abort a running or scheduled analysis. */
export function cancelAnalysis(): void {
  if (timer !== null) {
    window.clearTimeout(timer);
    timer = null;
  }
  controller?.abort();
  controller = null;
}
