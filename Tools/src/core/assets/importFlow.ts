import { useStudioStore } from "../../state/studioStore";
import { usePlaybackStore } from "../../state/playbackStore";
import { assetRuntime } from "../runtime/assetRuntime";
import { playbackController } from "../animation/playbackController";
import { autoMapRig } from "../rig/autoMap";
import { estimateSoles } from "../rig/sole";
import { inferClipRole, pickDefaultClip } from "../animation/clipSelection";
import { loadAssetFiles } from "./loader";
import { loadAssetSession } from "../session/service";
import type { AssetAssociation, LoadedAsset, UpAxis } from "../../types/asset";
import type { FootSoleEstimate, SoleReport } from "../../types/rig";
import { cloneJson } from "../../lib/misc";
import { studioRotationFromYUp } from "../world/frame";
import { regroundRoot } from "./unitAxis";
import { t } from "../../i18n";

let activeController: AbortController | null = null;

/** Files kept after a missing-dependency failure so a retry can add the rest. */
let pendingFiles: File[] = [];

/** Files the last failed import still needs, for the retry UI. */
export function getPendingImportFiles(): File[] {
  return [...pendingFiles];
}

/** Retry the last failed import with additional files added to the pending set. */
export async function retryImportWithFiles(extra: File[]): Promise<boolean> {
  const combined = [...pendingFiles, ...extra];
  pendingFiles = [];
  return importAssetFiles(combined);
}

/** Import dropped or picked files through the loader and wire the result into the studio. */
export async function importAssetFiles(files: File[]): Promise<boolean> {
  const store = useStudioStore.getState();
  if (files.length === 0) return false;
  const names = files.map((file) => file.name);
  if (store.persistence.dirty) {
    const proceed = window.confirm(t("asset-confirm-unsaved-import"));
    if (!proceed) return false;
  }
  const startedAt = performance.now();
  activeController?.abort();
  const controller = new AbortController();
  activeController = controller;
  store.assetLoadingStarted(names);
  store.log("info", "asset", t("asset-log-import-start", { names: names.join(t("asset-list-separator")) }));

  const outcome = await loadAssetFiles({
    files,
    upAxis: store.settings.upAxis,
    unitScale: store.settings.unitScale,
    onProgress: (progress) => useStudioStore.getState().assetLoadProgress(progress),
    signal: controller.signal,
  });

  if (!outcome.ok) {
    pendingFiles = outcome.error.retryable && outcome.error.missing !== undefined && outcome.error.missing.length > 0 ? files : [];
    const current = useStudioStore.getState();
    current.assetFailed(outcome.error);
    current.log("error", "asset", t("asset-error-import-failed", { message: outcome.error.message }));
    current.notice("error", t("asset-error-import-failed", { message: outcome.error.message }), outcome.error.detail);
    return false;
  }
  pendingFiles = [];
  if (controller.signal.aborted) return false;

  const { asset, warnings } = outcome;
  await commitLoadedAsset(asset, warnings, t("asset-done-imported"), performance.now() - startedAt);
  return true;
}

/** Wire a loaded asset into the runtime, stores, and its one active animation state. */
export async function commitLoadedAsset(
  asset: LoadedAsset,
  warnings: readonly string[],
  doneLabel: string,
  elapsedMs = 0,
  associations: AssetAssociation[] = [],
): Promise<void> {
  assetRuntime.replace(asset);
  const mapping = autoMapRig(assetRuntime.bones);
  useStudioStore.getState().setRigMapping(mapping);
  const sole = estimateSoles({
    bones: assetRuntime.bones,
    mapping,
    unitScale: asset.meta.appliedUnitScale,
    sampleCount: 8,
  });
  useStudioStore.getState().setSoleReport(sole);
  playbackController.attach(asset.root, asset.clips, mapping.root.bone);

  const priorFingerprint = useStudioStore.getState().persistence.savedFingerprint;
  const sameAsset = priorFingerprint !== null && priorFingerprint === asset.meta.fingerprint;
  let restoredSession = false;
  if (!sameAsset) {
    const saved = loadAssetSession(asset.meta.fingerprint);
    if (saved !== null) {
      useStudioStore.getState().applySessionSnapshot(saved);
      useStudioStore.getState().notice("info", t("asset-notice-session-applied"));
      restoredSession = true;
    } else if (priorFingerprint !== null) {
      useStudioStore.getState().resetParametersForNewAsset();
      useStudioStore.getState().log("info", "persistence", t("asset-log-reset-params"));
    }
  }

  // A new asset starts with no states until its first clip is active. Restored sessions keep
  // the states the designer already authored for this asset.
  if (!sameAsset && !restoredSession) useStudioStore.getState().replaceAnimations([]);

  useStudioStore.getState().assetReady(asset.meta, associations);
  useStudioStore.getState().ensureArchiveForAsset(asset.meta.fingerprint, asset.meta.name);

  const chosen = pickDefaultClip(asset.meta.clips);
  if (chosen !== null) {
    const index = asset.meta.clips.findIndex((clip) => clip.name === chosen.name);
    useStudioStore.getState().setActiveClip(chosen.name, index, chosen.duration);
    useStudioStore.getState().setClipRole(inferClipRole(chosen.name));
    useStudioStore.getState().syncAnimationForClip(chosen.name);
    usePlaybackStore.getState().setClip(chosen.name);
    playbackController.configure({
      speed: useStudioStore.getState().playback.speed,
      direction: useStudioStore.getState().playback.direction,
      loopMode: useStudioStore.getState().playback.loopMode,
      rootMotionMode: useStudioStore.getState().settings.rootMotionMode,
      rootMotionScale: useStudioStore.getState().preview.rootMotionScale,
      pelvisOffsetM: useStudioStore.getState().preview.pelvisOffsetM,
    });
  }

  const current = useStudioStore.getState();
  current.log("success", "asset", t("asset-log-loaded", {
    label: doneLabel,
    name: asset.meta.name,
    clips: t("asset-clip-count", { count: asset.meta.clips.length }),
    bones: t("asset-bone-count", { count: asset.meta.boneCount }),
    elapsed: elapsedMs > 0 ? t("asset-log-elapsed", { ms: Math.round(elapsedMs) }) : "",
  }));
  for (const warning of warnings) current.log("warn", "asset", warning);
  if (asset.meta.clips.length === 0) current.notice("warn", t("asset-notice-no-clips"));
}

/** Scale a sole estimate into a new unit scale; every stored length is in meters. */
function scaleSole(sole: FootSoleEstimate, factor: number): FootSoleEstimate {
  return {
    ...sole,
    offsetM: sole.offsetM * factor,
    bindLowestHeightM: sole.bindLowestHeightM === null ? null : sole.bindLowestHeightM * factor,
  };
}

/** Replace the runtime metadata and publish the same change to the store. */
function publishMeta(asset: LoadedAsset, patch: { appliedUnitScale?: number; sourceUpAxis?: UpAxis }): void {
  // The store freezes the meta it receives, so the runtime replaces its own copy instead of
  // writing into the frozen object.
  asset.meta = { ...asset.meta, ...patch };
  asset.bounds = regroundRoot(asset.root);
  assetRuntime.update(asset);
  playbackController.invalidate();
}

/**
 * Apply a new unit scale to the live asset. The loader wraps the scene in a normalization group
 * whose transform carries the source unit scale, so this only updates that group.
 */
export function applyUnitScaleToAsset(unitScale: number): boolean {
  const asset = assetRuntime.asset;
  if (asset === null || !(unitScale > 0)) return false;
  const applied = asset.meta.appliedUnitScale;
  if (!(applied > 0) || Math.abs(unitScale - applied) < 1e-9) return false;
  const factor = unitScale / applied;
  asset.root.scale.multiplyScalar(factor);
  publishMeta(asset, { appliedUnitScale: unitScale });
  const store = useStudioStore.getState();
  store.setAssetAppliedUnitScale(unitScale);
  const sole: SoleReport = store.rig.sole;
  store.setSoleReport({ left: scaleSole(sole.left, factor), right: scaleSole(sole.right, factor) });
  return true;
}

/** Re-normalize the live asset from a source axis. Z-up needs no rotation. */
export function applyUpAxisToAsset(upAxis: UpAxis): boolean {
  const asset = assetRuntime.asset;
  if (asset === null) return false;
  if (asset.meta.sourceUpAxis === upAxis) return false;
  asset.root.quaternion.set(0, 0, 0, 1);
  if (upAxis === "Y") asset.root.quaternion.copy(studioRotationFromYUp());
  publishMeta(asset, { sourceUpAxis: upAxis });
  useStudioStore.getState().setAssetSourceUpAxis(upAxis);
  return true;
}

/** Deep copy kept for callers that need a detached profile. */
export function snapshotProfile() {
  return cloneJson(useStudioStore.getState().profile);
}
