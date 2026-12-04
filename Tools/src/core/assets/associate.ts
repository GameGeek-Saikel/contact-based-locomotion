import type { AssetAssociation, AssetMeta, LoadedAsset } from "../../types/asset";
import { usePlaybackStore } from "../../state/playbackStore";
import { useStudioStore } from "../../state/studioStore";
import { playbackController } from "../animation/playbackController";
import { inferClipRole, pickDefaultClip } from "../animation/clipSelection";
import { assetRuntime } from "../runtime/assetRuntime";
import { disposeObject3D } from "./dispose";
import { loadAssetFiles } from "./loader";
import { createId } from "../../lib/misc";
import { t } from "../../i18n";

/** Configure the controller from the current store settings. */
function configureController(): void {
  const state = useStudioStore.getState();
  playbackController.configure({
    speed: state.playback.speed * state.preview.clipPlaybackScale,
    direction: state.playback.direction,
    loopMode: state.playback.loopMode,
    rootMotionMode: state.settings.rootMotionMode,
    rootMotionScale: state.preview.rootMotionScale,
    pelvisOffsetM: state.preview.pelvisOffsetM,
  });
}

/** Reattach the controller after the clip list changed and keep the visible clip. */
function reattach(asset: LoadedAsset, clipName: string | null): void {
  const state = useStudioStore.getState();
  const previousTime = playbackController.getTime();
  const wasPlaying = playbackController.isPlaying();
  playbackController.attach(asset.root, asset.clips, state.rig.mapping.root.bone);
  configureController();
  if (clipName !== null) {
    playbackController.setClip(clipName);
    playbackController.seek(previousTime);
    if (wasPlaying) playbackController.play();
  } else {
    playbackController.setClip(null);
  }
  usePlaybackStore.getState().syncFrame();
}

/** True when the supplemental skeleton shares enough bones to drive the primary character. */
function skeletonCompatible(primary: AssetMeta, supplement: AssetMeta): boolean {
  if (supplement.bones.length === 0) return true;
  const primaryNames = new Set(primary.bones.map((bone) => bone.name));
  const shared = supplement.bones.filter((bone) => primaryNames.has(bone.name)).length;
  return shared >= Math.max(1, Math.floor(supplement.bones.length * 0.5));
}

/**
 * Merge one animation file into the current character, the same way the demo bundle adds UAL2
 * and Expanded clips. The supplemental meshes are discarded; only its clips are kept.
 */
export async function associateAnimationFiles(files: File[]): Promise<boolean> {
  const store = useStudioStore.getState();
  const primary = assetRuntime.asset;
  if (files.length === 0) return false;
  if (primary === null) {
    store.notice("warn", t("asset-associate-need-primary"));
    return false;
  }
  const controller = new AbortController();
  store.log("info", "asset", t("asset-log-associate-start", {
    names: files.map((file) => file.name).join(t("asset-list-separator")),
  }));
  const outcome = await loadAssetFiles({
    files,
    upAxis: store.settings.upAxis,
    unitScale: store.settings.unitScale,
    onProgress: (progress) => useStudioStore.getState().assetLoadProgress(progress),
    signal: controller.signal,
  });
  if (!outcome.ok) {
    const message = outcome.error.message;
    useStudioStore.getState().notice("error", t("asset-notice-associate-failed", { message }), outcome.error.detail);
    useStudioStore.getState().log("error", "asset", t("asset-log-associate-failed", { message }));
    return false;
  }
  const supplement = outcome.asset;
  if (!skeletonCompatible(primary.meta, supplement.meta)) {
    disposeObject3D(supplement.root);
    useStudioStore.getState().notice("error", t("asset-error-skeleton-mismatch"));
    return false;
  }
  const existing = new Set(primary.meta.clips.map((clip) => clip.name));
  const addedClips = supplement.clips.filter((clip) => !existing.has(clip.name));
  const addedInfos = supplement.meta.clips
    .filter((clip) => !existing.has(clip.name))
    .map((clip) => ({ ...clip, source: supplement.meta.name }));
  if (addedClips.length === 0) {
    disposeObject3D(supplement.root);
    useStudioStore.getState().notice("warn", t("asset-notice-no-new-clips"));
    return false;
  }
  const merged: LoadedAsset = {
    ...primary,
    clips: [...primary.clips, ...addedClips],
    meta: {
      ...primary.meta,
      clips: [...primary.meta.clips, ...addedInfos],
      fileSize: primary.meta.fileSize + supplement.meta.fileSize,
      extraFiles: [...primary.meta.extraFiles, supplement.meta.name].filter((name, index, list) => list.indexOf(name) === index),
    },
  };
  const association: AssetAssociation = {
    id: createId("assoc"),
    name: supplement.meta.name,
    source: supplement.meta.name,
    clipNames: addedClips.map((clip) => clip.name),
    fileSize: supplement.meta.fileSize,
  };
  const currentClip = useStudioStore.getState().clip.name;
  assetRuntime.update(merged);
  reattach(merged, currentClip);
  const current = useStudioStore.getState();
  current.assetAssociationsUpdated(merged.meta, [...current.asset.associations, association]);
  disposeObject3D(supplement.root);
  current.notice("success", t("asset-notice-associated", { name: association.name, count: addedClips.length }));
  current.log("success", "asset", t("asset-log-associated", { name: association.name, count: addedClips.length }));
  return true;
}

/** Remove one supplemental pack and rebuild the remaining clip list. */
export function removeAnimationAssociation(id: string): boolean {
  const store = useStudioStore.getState();
  const asset = assetRuntime.asset;
  const association = store.asset.associations.find((entry) => entry.id === id);
  if (asset === null || association === undefined) return false;
  const removed = new Set(association.clipNames);
  const clips = asset.clips.filter((clip) => !removed.has(clip.name));
  const infos = asset.meta.clips.filter((clip) => !removed.has(clip.name));
  const meta: AssetMeta = {
    ...asset.meta,
    clips: infos,
    fileSize: Math.max(0, asset.meta.fileSize - association.fileSize),
    extraFiles: asset.meta.extraFiles.filter((name) => name !== association.name),
  };
  const next: LoadedAsset = { ...asset, clips, meta };
  const previousClip = store.clip.name;
  const keepsClip = previousClip !== null && clips.some((clip) => clip.name === previousClip);
  const chosen = keepsClip ? previousClip : (pickDefaultClip(infos)?.name ?? null);
  assetRuntime.update(next);
  reattach(next, chosen);
  if (chosen !== null) {
    const index = infos.findIndex((clip) => clip.name === chosen);
    const duration = infos[index]?.duration ?? 0;
    store.setActiveClip(chosen, index, duration);
    store.setClipRole(inferClipRole(chosen));
    store.syncAnimationForClip(chosen);
  } else {
    store.setActiveClip(null, -1, 0);
  }
  usePlaybackStore.getState().setClip(chosen);
  const remaining = store.asset.associations.filter((entry) => entry.id !== id);
  store.assetAssociationsUpdated(meta, remaining);
  store.notice("info", t("asset-notice-association-removed", { name: association.name }));
  store.log("info", "asset", t("asset-log-association-removed", {
    name: association.name,
    count: association.clipNames.length,
  }));
  return true;
}

/** Remove every supplemental pack, keeping the primary clips. */
export function removeAllAnimationAssociations(): number {
  let removed = 0;
  while (true) {
    const association = useStudioStore.getState().asset.associations[0];
    if (association === undefined) break;
    if (!removeAnimationAssociation(association.id)) break;
    removed += 1;
  }
  return removed;
}
