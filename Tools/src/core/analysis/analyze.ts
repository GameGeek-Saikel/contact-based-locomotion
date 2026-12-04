/**
 * Analyzer entry point. Clones the asset, samples the clip, runs the shared post-processing
 * pipeline (worker first, main-thread fallback), and assembles the analysis result.
 */

import type { AnalysisResult, AnalysisTimings, ClipLoopClassification } from "../../types/analysis";
import { ALGORITHM_VERSION } from "../../types/analysis";
import { classifyClipLoop, footHeightSeries } from "./loop";
import type { Foot } from "../../types/common";
import type { FootSoleEstimate, SoleReport } from "../../types/rig";
import { REQUIRED_BONE_SLOTS } from "../../types/rig";
import type { AnalyzeClip, AnalyzeInput } from "./api";
import type { RawSampledClip } from "./postprocess";
import { t } from "../../i18n";
import { stableHash } from "./postprocess";
import { sampleClip } from "./sampler";
import { postprocessAsync } from "./worker";

function now(): number {
  return typeof performance !== "undefined" ? performance.now() : Date.now();
}

function abortError(): Error {
  const error = new Error(t("analysis-cancelled"));
  error.name = "AbortError";
  return error;
}

function throwIfAborted(signal: AbortSignal): void {
  if (signal.aborted) throw abortError();
}

/** Hash of every input that can move a metric, plus the algorithm version. */
function computeSettingsHash(
  input: AnalyzeInput,
  raw: RawSampledClip,
  durationS: number,
  loop: ClipLoopClassification,
): string {
  const settings = input.settings;
  const parts: Array<string | number | boolean | null> = [
    ALGORITHM_VERSION,
    input.clipName,
    durationS,
    input.boneNames.root,
    input.boneNames.hips,
    input.boneNames.leftFoot,
    input.boneNames.rightFoot,
    input.boneNames.leftToe,
    input.boneNames.rightToe,
    input.sole.left.method,
    input.sole.left.offsetM,
    input.sole.left.pointCount,
    input.sole.right.method,
    input.sole.right.offsetM,
    input.sole.right.pointCount,
    raw.soleMethod.left,
    raw.soleMethod.right,
    raw.solePointCount.left,
    raw.solePointCount.right,
    input.contactOffsets.left,
    input.contactOffsets.right,
    input.mass,
    input.unitScale,
    input.sourceUpAxis,
    input.clipLoop ?? null,
    input.loopOverride ?? null,
    loop.mode,
    loop.source,
    loop.score,
    settings.gravityMps2,
    settings.contactHeightToleranceM,
    settings.contactMinFrames,
    settings.contactExitFactor,
    settings.contactMode,
    settings.sampleRateHz,
    settings.smoothingFrames,
    settings.slipThresholdM,
    settings.unitScale,
    settings.upAxis,
    settings.rootMotionMode,
  ];
  return stableHash(parts);
}

/** Report the sole method the analysis actually used, not only the requested one. */
function effectiveSole(input: AnalyzeInput, raw: RawSampledClip): SoleReport {
  const build = (foot: Foot): FootSoleEstimate => {
    const requested = input.sole[foot];
    return {
      method: raw.soleMethod[foot],
      offsetM: raw.soleOffsetM[foot],
      pointCount: raw.solePointCount[foot],
      referenceBone: requested.referenceBone,
      bindLowestHeightM: raw.bindLowestHeightM[foot],
      note: raw.soleNote[foot],
    };
  };
  return { left: build("left"), right: build("right") };
}

/** Assemble the status and the primary reason when the result is not fully reliable. */
function resolveStatus(
  result: Awaited<ReturnType<typeof postprocessAsync>>["result"],
  raw: RawSampledClip,
): { status: AnalysisResult["status"]; statusReason?: string } {
  const hasError = result.warnings.some((warning) => warning.severity === "error");
  const missingOptional = raw.missingBones.some((slot) => !REQUIRED_BONE_SLOTS.includes(slot));
  if (hasError) return { status: "partial", statusReason: t("analysis-status-error") };
  if (result.contacts.length === 0) {
    return { status: "partial", statusReason: t("analysis-status-no-contact") };
  }
  if (result.confidence.level === "low") {
    return {
      status: "partial",
      statusReason: t("analysis-status-low-confidence", {
        reason: result.confidence.reasons[0] ?? t("analysis-status-low-confidence-fallback"),
      }),
    };
  }
  if (missingOptional) return { status: "partial", statusReason: t("analysis-status-missing-optional") };
  return { status: "ok" };
}

/** Analyze one clip. Never mutates the live scene and never reads the store. */
export const analyzeClip: AnalyzeClip = async (input: AnalyzeInput): Promise<AnalysisResult> => {
  const startedAt = now();
  throwIfAborted(input.signal);
  const clip = input.clips.find((candidate) => candidate.name === input.clipName);
  if (clip === undefined) throw new Error(t("analysis-clip-not-found", { name: input.clipName }));
  if (!(clip.duration > 0)) throw new Error(t("analysis-clip-zero-duration"));
  const unitScale = Number.isFinite(input.unitScale) && input.unitScale > 0 ? input.unitScale : 1;

  const samplingStarted = now();
  const raw = await sampleClip({
    root: input.root,
    clip,
    boneNames: input.boneNames,
    sole: input.sole,
    sampleRateHz: input.settings.sampleRateHz,
    sourceUpAxis: input.sourceUpAxis,
    signal: input.signal,
    onProgress: input.onProgress,
  });
  const samplingMs = now() - samplingStarted;
  throwIfAborted(input.signal);

  // The loop mode must come from the sampled motion, not the file name. The binding hint only
  // tips the score; the manual override wins.
  const loop = classifyClipLoop({
    clipName: input.clipName,
    durationS: raw.durationS,
    tracks: clip.tracks,
    rootPosition: raw.rootPosition,
    rootYaw: raw.rootYaw,
    feet: {
      left: {
        height: footHeightSeries(raw.feet.left.solePoints, raw.feet.left.pointCount, raw.sampleCount),
        position: raw.feet.left.solePoints,
      },
      right: {
        height: footHeightSeries(raw.feet.right.solePoints, raw.feet.right.pointCount, raw.sampleCount),
        position: raw.feet.right.solePoints,
      },
    },
    sampleCount: raw.sampleCount,
    rootBoneName: input.boneNames.root,
    groundToleranceM: input.settings.contactHeightToleranceM + Math.max(0, input.contactOffsets.left, input.contactOffsets.right),
    metadataHint: input.clipLoop ?? null,
    override: input.loopOverride ?? null,
  });

  input.onProgress({ phase: "processing", ratio: 0.8, message: t("analysis-progress-processing") });
  const processingStarted = now();
  const postprocess = await postprocessAsync(
    raw,
    {
      settings: input.settings,
      tuning: input.tuning,
      mass: input.mass,
      contactOffsets: input.contactOffsets,
      unitScale,
      clipLoop: loop.mode === "loop",
    },
    input.signal,
  );
  const processingMs = now() - processingStarted;
  throwIfAborted(input.signal);
  input.onProgress({ phase: "assembling", ratio: 0.97, message: t("analysis-progress-assembling") });

  const result = postprocess.result;
  const status = resolveStatus(result, raw);
  const timings: AnalysisTimings = {
    samplingMs,
    processingMs,
    totalMs: now() - startedAt,
    sampledFrames: raw.sampleCount,
    usedWorker: postprocess.usedWorker,
  };
  const analysis: AnalysisResult = {
    clipName: input.clipName,
    clipRole: input.clipRole,
    loop,
    status: status.status,
    ...(status.statusReason === undefined ? {} : { statusReason: status.statusReason }),
    metrics: result.metrics,
    readouts: result.readouts,
    series: result.series,
    contacts: result.contacts,
    events: result.events,
    warnings: result.warnings,
    confidence: result.confidence,
    missingBones: raw.missingBones,
    sole: effectiveSole(input, raw),
    rootMotionDetected: result.rootMotionDetected,
    groundVelocity: result.groundVelocity,
    groundVelocityRefined: result.groundVelocityRefined,
    timings,
    algorithmVersion: ALGORITHM_VERSION,
    settingsHash: computeSettingsHash(input, raw, raw.durationS, loop),
  };
  input.onProgress({ phase: "done", ratio: 1, message: t("analysis-progress-done") });
  return analysis;
};
