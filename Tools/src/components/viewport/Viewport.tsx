import { useCallback, useEffect, useRef, useState } from "react";
import type { DragEvent } from "react";
import { useT } from "../../i18n/react";
import type { ImportError, LoadProgress } from "../../types/asset";
import { importAssetFiles, retryImportWithFiles } from "../../core/assets/importFlow";
import { loadDemoAssets } from "../../core/assets/demoAssets";
import { ViewportRuntime } from "../../core/render/viewportRuntime";
import { useStudioStore } from "../../state/studioStore";
import { ViewportBanner } from "./ViewportBanner";
import { ViewportEmptyState } from "./ViewportEmptyState";
import { ViewportFallback } from "./ViewportFallback";
import { ViewportCameraTools } from "./ViewportCameraTools";
import { ViewportChart } from "./ViewportChart";
import { ViewportClipLabel } from "./ViewportClipLabel";
import { ViewportDebugBar } from "./ViewportDebugBar";
import { ViewportGridButton } from "./ViewportGridButton";
import { ViewportViewMenu } from "./ViewportViewMenu";

/** File picker filter: every supported container plus the dependency types a glTF can need. */
const ACCEPT = ".fbx,.glb,.gltf,.bin,.png,.jpg,.jpeg,.webp,.ktx2,.ktx,.json";

/** Message id for each loader phase. */
const PHASE_MESSAGE_IDS: Record<LoadProgress["phase"], string> = {
  reading: "viewport-phase-reading",
  parsing: "viewport-phase-parsing",
  preparing: "viewport-phase-preparing",
  done: "viewport-phase-done",
};

/** True when the drag payload carries files. */
function hasFiles(event: DragEvent<HTMLDivElement>): boolean {
  const types = event.dataTransfer.types;
  for (let index = 0; index < types.length; index += 1) {
    if (types[index] === "Files") return true;
  }
  return false;
}

/**
 * The center preview region: WebGL stage, empty state, and import errors.
 *
 * The renderer is created once per WebGL availability change. Asset and analysis updates reach
 * the stage through the runtime polling loop, not through React re-renders.
 */
export default function Viewport(): React.JSX.Element {
  const t = useT();
  const webgl = useStudioStore((state) => state.webglAvailable);
  const asset = useStudioStore((state) => state.asset);
  const stageHostRef = useRef<HTMLDivElement | null>(null);
  const pickerRef = useRef<HTMLInputElement | null>(null);
  const retryModeRef = useRef(false);
  const dragDepthRef = useRef(0);
  const [dragging, setDragging] = useState(false);
  const [runtimeFailure, setRuntimeFailure] = useState<string | null>(null);
  const [dismissedError, setDismissedError] = useState<ImportError | null>(null);
  const [noClipsDismissed, setNoClipsDismissed] = useState(false);

  useEffect(() => {
    if (!webgl) return;
    const host = stageHostRef.current;
    if (host === null) return;
    let runtime: ViewportRuntime | null = null;
    try {
      runtime = new ViewportRuntime(host, {
        onContextLost: () => {
          const store = useStudioStore.getState();
          store.setWebglAvailable(false);
          store.log("error", "app", t("viewport-context-lost-log"));
          store.notice("error", t("viewport-context-lost-notice"));
        },
      });
      setRuntimeFailure(null);
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      setRuntimeFailure(message);
      useStudioStore.getState().setWebglAvailable(false);
      useStudioStore.getState().log("error", "app", t("viewport-renderer-init-failed-log", { message }));
    }
    return () => {
      runtime?.dispose();
    };
  }, [webgl]);

  const pickFiles = useCallback((retry: boolean) => {
    retryModeRef.current = retry;
    pickerRef.current?.click();
  }, []);

  const importFiles = useCallback((files: File[]) => {
    if (files.length === 0) return;
    if (retryModeRef.current) {
      retryModeRef.current = false;
      void retryImportWithFiles(files);
      return;
    }
    void importAssetFiles(files);
  }, []);

  const onDragEnter = (event: DragEvent<HTMLDivElement>): void => {
    event.preventDefault();
    if (!hasFiles(event)) return;
    dragDepthRef.current += 1;
    setDragging(true);
  };

  const onDragOver = (event: DragEvent<HTMLDivElement>): void => {
    event.preventDefault();
    if (hasFiles(event)) event.dataTransfer.dropEffect = "copy";
  };

  const onDragLeave = (event: DragEvent<HTMLDivElement>): void => {
    event.preventDefault();
    if (!hasFiles(event)) return;
    dragDepthRef.current = Math.max(0, dragDepthRef.current - 1);
    if (dragDepthRef.current === 0) setDragging(false);
  };

  const onDrop = (event: DragEvent<HTMLDivElement>): void => {
    event.preventDefault();
    dragDepthRef.current = 0;
    setDragging(false);
    if (!hasFiles(event)) return;
    importFiles(Array.from(event.dataTransfer.files));
  };

  const hasAsset = asset.meta !== null;
  const loading = asset.status === "loading";
  const errorWithAsset = hasAsset && asset.error !== null && asset.error !== dismissedError;
  const noClips = hasAsset && asset.status === "ready" && (asset.meta?.clips.length ?? 0) === 0;
  const showFallback = !webgl;
  const showEmpty = !hasAsset && !loading && !showFallback;
  const missingNames = asset.missing.map((missing) => missing.name);
  const errorDetail =
    hasAsset && asset.error !== null
      ? missingNames.length > 0
        ? t("viewport-error-missing-files", {
            message: asset.error.message,
            names: missingNames.join(t("viewport-list-separator")),
          })
        : asset.error.message
      : undefined;

  return (
    <div
      className="viewport-root"
      data-dragging={dragging}
      onDragEnter={onDragEnter}
      onDragOver={onDragOver}
      onDragLeave={onDragLeave}
      onDrop={onDrop}
    >
      {webgl && (
        <div className="viewport-stage" ref={stageHostRef} role="img" aria-label={t("viewport-stage-label")} />
      )}

      {webgl && <ViewportClipLabel />}

      {webgl && (
        <div className="viewport-top-tools">
          <ViewportCameraTools disabled={!hasAsset || loading} />
          <ViewportGridButton />
          <ViewportViewMenu />
        </div>
      )}

      {webgl && hasAsset && <ViewportChart />}

      {webgl && hasAsset && <ViewportDebugBar />}

      {showFallback && (
        <ViewportFallback message={runtimeFailure ?? t("viewport-fallback-message")} />
      )}

      {loading && (
        <ViewportBanner
          level="info"
          title={
            asset.progress === null
              ? t("viewport-importing")
              : t("viewport-importing-file", {
                  file: asset.progress.file,
                  percent: Math.round(asset.progress.ratio * 100),
                })
          }
          detail={
            asset.progress === null
              ? undefined
              : t("viewport-import-phase", { phase: t(PHASE_MESSAGE_IDS[asset.progress.phase]) })
          }
        />
      )}

      {errorWithAsset && (
        <ViewportBanner
          level="error"
          title={t("viewport-previous-import-failed")}
          detail={errorDetail}
          action={
            asset.error !== null && asset.error.retryable
              ? { label: t("viewport-retry-with-files"), onClick: () => pickFiles(true) }
              : undefined
          }
          onDismiss={asset.error === null ? undefined : () => setDismissedError(asset.error)}
        />
      )}

      {noClips && !noClipsDismissed && (
        <ViewportBanner
          level="warn"
          title={t("viewport-no-clips-title")}
          detail={t("viewport-no-clips-detail")}
          onDismiss={() => setNoClipsDismissed(true)}
        />
      )}

      {showEmpty && (
        <ViewportEmptyState
          error={asset.error}
          loading={loading}
          progress={asset.progress}
          onImport={() => pickFiles(false)}
          onRetry={() => pickFiles(true)}
          onLoadDemo={() => void loadDemoAssets()}
        />
      )}

      {dragging && (
        <div className="viewport-drop-veil" aria-hidden="true">
          <span className="viewport-drop-title">{t("viewport-drop-title")}</span>
          <span className="viewport-drop-hint">{t("viewport-drop-hint")}</span>
        </div>
      )}

      <input
        ref={pickerRef}
        type="file"
        accept={ACCEPT}
        multiple
        className="sr-only"
        aria-label={t("viewport-choose-files")}
        onChange={(event) => {
          const files = event.currentTarget.files === null ? [] : Array.from(event.currentTarget.files);
          event.currentTarget.value = "";
          importFiles(files);
        }}
      />
    </div>
  );
}
