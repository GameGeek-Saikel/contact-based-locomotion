import type { AssetAssociation, LoadedAsset } from "../../types/asset";
import { useStudioStore } from "../../state/studioStore";
import { disposeObject3D } from "./dispose";
import { loadAssetFiles } from "./loader";
import { commitLoadedAsset } from "./importFlow";
import { DEMO_BUNDLE_NAME } from "./demoClips";
import type { DemoSource } from "./demoClips";
import { t } from "../../i18n";
import { isLocalFilePage, matchDemoFiles, pickDemoFolder } from "./demoAssetFiles";

/** One source file of the demo bundle. Paths are relative to Demo/Assets. */
export interface DemoAssetSpec {
  id: string;
  source: DemoSource;
  file: string;
  path: string;
  description: string;
}

/** Demo bundle order. UAL1 is the primary character; the others supply clips. */
export const DEMO_ASSETS: readonly DemoAssetSpec[] = [
  {
    id: "ual1",
    source: "UAL1",
    file: "UAL1.glb",
    path: "UniversalAnimationLibrary/UAL1.glb",
    get description() { return t("asset-demo-ual1-desc"); },
  },
  {
    id: "ual2",
    source: "UAL2",
    file: "UAL2.glb",
    path: "UniversalAnimationLibrary2/UAL2.glb",
    get description() { return t("asset-demo-ual2-desc"); },
  },
  {
    id: "expanded",
    source: "Expanded",
    file: "UAL_Expanded.glb",
    path: "AiExpandedAssets/UAL_Expanded.glb",
    get description() { return t("asset-demo-expanded-desc"); },
  },
];

/**
 * Root-motion sources for the four turn clips.
 *
 * The in-place UAL turns keep their stepping pose but have the body yaw stripped; the matching
 * `_RM` file carries the root rotation that makes the pivot visible. The bundle uses these only
 * to replace the turn clips, so the rest of the demo keeps its in-place animation.
 */
export interface DemoTurnAssetSpec {
  id: string;
  source: DemoSource;
  file: string;
  path: string;
  /** Clip names taken from this file. */
  clips: readonly string[];
}

/** Root-motion turn sources, one per UAL pack that owns turn clips. */
export const DEMO_TURN_ASSETS: readonly DemoTurnAssetSpec[] = [
  {
    id: "ual1-rm-turns",
    source: "UAL1",
    file: "UAL1_RM.glb",
    path: "UniversalAnimationLibrary/UAL1_RM.glb",
    clips: ["Turn90_L", "Turn90_R"],
  },
  {
    id: "ual2-rm-turns",
    source: "UAL2",
    file: "UAL2_RM.glb",
    path: "UniversalAnimationLibrary2/UAL2_RM.glb",
    clips: ["Turn180_L", "Turn180_R"],
  },
];

/** Directory that holds the demo GLB files, resolved from the running page. */
export function demoAssetBaseUrl(): URL {
  return new URL("../../Demo/Assets/", window.location.href);
}

/** Fetch one demo GLB as a File so it enters the normal import pipeline. */
export async function fetchDemoAssetFile(
  spec: Pick<DemoAssetSpec, "file" | "path">,
  signal: AbortSignal,
): Promise<File> {
  const url = new URL(spec.path, demoAssetBaseUrl());
  const response = await fetch(url, { signal });
  if (!response.ok) throw new Error(spec.file + " (HTTP " + response.status + ")");
  const blob = await response.blob();
  return new File([blob], spec.file, { type: "model/gltf-binary", lastModified: 0 });
}

/** One supplemental GLB and the pack name shown by the clip filter. */
export interface DemoSupplement {
  asset: LoadedAsset;
  source: DemoSource;
}

/**
 * Merge the primary character with clips from the supplemental packs.
 *
 * Clips bind by node name, so the shared UAL skeleton lets UAL2 and Expanded clips drive the
 * UAL1 character. Duplicate names keep the first (primary) clip.
 */
export function mergeDemoAssets(primary: LoadedAsset, supplements: readonly DemoSupplement[]): LoadedAsset {
  const clips = [...primary.clips];
  const clipInfos = primary.meta.clips.map((clip) => ({ ...clip, source: DEMO_ASSETS[0]?.source ?? primary.meta.name }));
  const seen = new Set(clips.map((clip) => clip.name));
  for (const supplement of supplements) {
    for (const [index, clip] of supplement.asset.clips.entries()) {
      if (seen.has(clip.name)) continue;
      seen.add(clip.name);
      clips.push(clip);
      const info = supplement.asset.meta.clips[index];
      if (info !== undefined) clipInfos.push({ ...info, source: supplement.source });
    }
  }
  const extraFiles = [
    ...primary.meta.extraFiles,
    ...supplements.map((supplement) => supplement.asset.meta.name),
  ].filter((name, index, list) => list.indexOf(name) === index);
  const fileSize = supplements.reduce((total, supplement) => total + supplement.asset.meta.fileSize, primary.meta.fileSize);
  return {
    ...primary,
    clips,
    meta: {
      ...primary.meta,
      name: DEMO_BUNDLE_NAME,
      fileSize,
      clips: clipInfos,
      extraFiles,
    },
  };
}

/**
 * Replace named clips in a merged asset with clips from a root-motion source.
 *
 * The name, source label, and pack association stay those of the original clip; only the track
 * data changes. This keeps the turn rows labelled UAL1/UAL2 while the preview receives the
 * root rotation. The replacement source is released after this call, as in the normal supplement
 * merge.
 */
export function replaceDemoClips(
  target: LoadedAsset,
  source: LoadedAsset,
  clipNames: readonly string[],
): LoadedAsset {
  const replacements = new Map<string, { clip: (typeof target.clips)[number]; info: (typeof target.meta.clips)[number] | undefined }>();
  for (const name of clipNames) {
    const index = source.clips.findIndex((clip) => clip.name === name);
    if (index < 0) continue;
    const clip = source.clips[index];
    if (clip === undefined) continue;
    replacements.set(name, { clip, info: source.meta.clips[index] });
  }
  if (replacements.size === 0) return target;
  const clips = target.clips.map((clip) => replacements.get(clip.name)?.clip ?? clip);
  const clipInfos = target.meta.clips.map((info) => {
    const replacement = replacements.get(info.name);
    if (replacement === undefined) return info;
    return { ...(replacement.info ?? info), source: info.source };
  });
  return {
    ...target,
    clips,
    meta: {
      ...target.meta,
      fileSize: target.meta.fileSize + source.meta.fileSize,
      clips: clipInfos,
      extraFiles: [...target.meta.extraFiles, source.meta.name].filter(
        (name, index, list) => list.indexOf(name) === index,
      ),
    },
  };
}

let activeDemoLoad: AbortController | null = null;

/** Reads one bundle file; a served page requests it, a local page asks for the folder once. */
type DemoFileSource = (spec: Pick<DemoAssetSpec, "file" | "path">) => Promise<File>;

/**
 * Load the demo UAL bundle from the page-relative Demo/Assets directory.
 *
 * A served page requests the six GLBs. A page opened over the local-file protocol cannot fetch
 * sibling files, so it asks for the extracted package folder and reads the same six files from
 * the selection; cancelling the folder picker leaves the studio empty for a manual import.
 */
export async function loadDemoAssets(): Promise<boolean> {
  if (activeDemoLoad !== null) return false;
  const store = useStudioStore.getState();
  if (typeof window === "undefined") return false;

  const controller = new AbortController();
  activeDemoLoad = controller;
  const names = [...DEMO_ASSETS, ...DEMO_TURN_ASSETS].map((spec) => spec.file);
  try {
    let source: DemoFileSource;
    if (isLocalFilePage()) {
      store.log("info", "asset", t("asset-log-demo-file-mode"));
      const selected = await pickDemoFolder();
      if (controller.signal.aborted) return false;
      if (selected.length === 0) return false;
      const matched = matchDemoFiles(selected, [...DEMO_ASSETS, ...DEMO_TURN_ASSETS]);
      const primaryPath = DEMO_ASSETS[0]?.path ?? "";
      if (!matched.has(primaryPath)) {
        const message = t("asset-log-demo-not-found", { message: "Demo/Assets" });
        store.log("info", "asset", message);
        store.notice("error", message);
        return false;
      }
      source = (spec) => {
        const file = matched.get(spec.path);
        return file === undefined ? Promise.reject(new Error(spec.file)) : Promise.resolve(file);
      };
    } else {
      source = (spec) => fetchDemoAssetFile(spec, controller.signal);
    }

    store.log("info", "asset", t("asset-log-demo-loading", { name: DEMO_BUNDLE_NAME }));
    const files: File[] = [];
    for (const spec of DEMO_ASSETS) {
      if (controller.signal.aborted) return false;
      files.push(await source(spec));
    }
    if (controller.signal.aborted) return false;

    store.assetLoadingStarted(names);
    const assets: LoadedAsset[] = [];
    const warnings: string[] = [];
    for (const [index, file] of files.entries()) {
      if (controller.signal.aborted) return false;
      const outcome = await loadAssetFiles({
        files: [file],
        upAxis: useStudioStore.getState().settings.upAxis,
        unitScale: useStudioStore.getState().settings.unitScale,
        onProgress: (progress) => useStudioStore.getState().assetLoadProgress({
          ...progress,
          file: DEMO_ASSETS[index]?.file ?? progress.file,
        }),
        signal: controller.signal,
      });
      if (!outcome.ok) {
        if (controller.signal.aborted) return false;
        useStudioStore.getState().assetFailed(outcome.error);
        useStudioStore.getState().notice("error", t("asset-notice-demo-parse-failed", { message: outcome.error.message }), outcome.error.detail);
        return false;
      }
      assets.push(outcome.asset);
      warnings.push(...outcome.warnings);
    }
    if (controller.signal.aborted) return false;

    const primary = assets[0];
    if (primary === undefined) return false;
    const supplements = assets.slice(1).map((asset, index) => ({
      asset,
      source: DEMO_ASSETS[index + 1]?.source ?? "UAL2",
    }));
    let merged = mergeDemoAssets(primary, supplements);
    // The in-place turn clips have their body yaw stripped. Replace just those clips with the
    // matching root-motion version so the preview can show the pivot without loading a second
    // visible character. A missing RM file keeps the in-place clip and reports a warning.
    for (const spec of DEMO_TURN_ASSETS) {
      if (controller.signal.aborted) return false;
      try {
        const file = await source(spec);
        const outcome = await loadAssetFiles({
          files: [file],
          upAxis: useStudioStore.getState().settings.upAxis,
          unitScale: useStudioStore.getState().settings.unitScale,
          onProgress: (progress) => useStudioStore.getState().assetLoadProgress({
            ...progress,
            file: spec.file,
          }),
          signal: controller.signal,
        });
        if (!outcome.ok) {
          warnings.push(t("asset-warning-turn-source-failed", { file: spec.file }));
          continue;
        }
        merged = replaceDemoClips(merged, outcome.asset, spec.clips);
        warnings.push(...outcome.warnings);
        disposeObject3D(outcome.asset.root);
      } catch (error) {
        if (controller.signal.aborted) return false;
        const message = error instanceof Error ? error.message : String(error);
        warnings.push(t("asset-warning-turn-source-unavailable", { file: spec.file, message }));
      }
    }
    const seen = new Set(primary.meta.clips.map((clip) => clip.name));
    const associations: AssetAssociation[] = [];
    for (const [index, supplement] of supplements.entries()) {
      const spec = DEMO_ASSETS[index + 1];
      const clipNames = supplement.asset.meta.clips
        .filter((clip) => !seen.has(clip.name))
        .map((clip) => clip.name);
      for (const name of clipNames) seen.add(name);
      associations.push({
        id: "demo-" + (spec?.id ?? String(index)),
        name: supplement.asset.meta.name,
        source: supplement.source,
        clipNames,
        fileSize: supplement.asset.meta.fileSize,
      });
    }
    for (const supplement of supplements) disposeObject3D(supplement.asset.root);
    await commitLoadedAsset(merged, warnings, t("asset-done-demo-loaded"), 0, associations);
    return true;
  } catch (error) {
    if (controller.signal.aborted) return false;
    const message = error instanceof Error ? error.message : String(error);
    store.log("info", "asset", t("asset-log-demo-not-found", { message }));
    store.notice("error", t("asset-log-demo-not-found", { message }));
    return false;
  } finally {
    if (activeDemoLoad === controller) activeDemoLoad = null;
  }
}
