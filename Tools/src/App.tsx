import { useEffect } from "react";
import { TopBar } from "./components/shell/TopBar";
import { StatusBar } from "./components/shell/StatusBar";
import { Splitter } from "./components/shell/Splitter";
import { NotificationHost } from "./components/shell/NotificationHost";
import Viewport from "./components/viewport/Viewport";
import DebugPanel from "./components/debug-panel/DebugPanel";
import ParameterPanel from "./components/parameter-panel/ParameterPanel";
import Timeline from "./components/timeline/Timeline";
import { useStudioStore } from "./state/studioStore";
import { usePlaybackStore } from "./state/playbackStore";
import { installEffects } from "./state/effects";
import { StartDialog } from "./components/shell/StartDialog";
import { HelpDialog } from "./components/shell/HelpDialog";
import { LogDialog } from "./components/shell/LogDialog";
import { NewArchiveDialog } from "./components/shell/NewArchiveDialog";
import { ChevronLeftIcon, ChevronRightIcon } from "./components/shell/icons";
import { switchTimelineClip } from "./components/timeline/switchClip";
import { emitAppEvent } from "./state/events";
import { useT } from "./i18n/react";
import { i18n } from "./i18n";
import { scheduleAnalysis } from "./core/analysis/runner";

/** Move the preview to the previous or next clip in the asset. */
function cycleClip(offset: number): void {
  const studio = useStudioStore.getState();
  const clips = studio.asset.meta?.clips ?? [];
  if (clips.length === 0) return;
  const current = clips.findIndex((clip) => clip.name === studio.clip.name);
  const next = ((current < 0 ? 0 : current) + offset + clips.length) % clips.length;
  const clip = clips[next];
  if (clip !== undefined) switchTimelineClip(clip);
}

function isEditableTarget(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) return false;
  return (
    target.tagName === "INPUT" ||
    target.tagName === "TEXTAREA" ||
    target.tagName === "SELECT" ||
    target.isContentEditable
  );
}

/** Studio root: four live regions, the menu header, and global shortcuts. */
export function App(): React.JSX.Element {
  const t = useT();
  const ui = useStudioStore((state) => state.ui);
  const webgl = useStudioStore((state) => state.webglAvailable);
  const booted = useStudioStore((state) => state.booted);

  useEffect(() => installEffects(), []);

  useEffect(
    () => i18n.subscribe(() => {
      const store = useStudioStore.getState();
      store.refreshLocale();
      // Analysis warnings, event labels, and readouts are text captured at run time; re-run the
      // current clip so those results match the newly selected locale.
      if (store.asset.meta !== null) scheduleAnalysis();
    }),
    [],
  );

  useEffect(() => {
    useStudioStore.getState().setBooted(true);
  }, []);

  useEffect(() => {
    const onKeyDown = (event: KeyboardEvent): void => {
      const playback = usePlaybackStore.getState();
      const studio = useStudioStore.getState();
      if (event.ctrlKey || event.metaKey) {
        const key = event.key.toLowerCase();
        if (key === "s") {
          event.preventDefault();
          const result = studio.saveCurrentArchive();
          studio.notice(result.ok ? "success" : "error", result.message ?? t(result.ok ? "menu-file-save-ok" : "menu-file-save-failed"));
        } else if (key === "e") {
          event.preventDefault();
          studio.exportProfileToml();
        } else if (key === "n") {
          event.preventDefault();
          studio.requestNewArchive();
        } else if (key === "o") {
          event.preventDefault();
          studio.openArchiveDialog("open");
        }
        return;
      }
      if (isEditableTarget(event.target)) return;
      if (event.key === " " && event.target instanceof HTMLElement && (event.target.tagName === "BUTTON" || event.target.tagName === "A")) {
        return;
      }
      switch (event.key) {
        case " ":
          event.preventDefault();
          playback.toggle();
          break;
        case "ArrowLeft":
          event.preventDefault();
          if (event.shiftKey) playback.seekBy(-10 / studio.playback.frameRate);
          else playback.stepFrames(-1, studio.playback.frameRate);
          break;
        case "ArrowRight":
          event.preventDefault();
          if (event.shiftKey) playback.seekBy(10 / studio.playback.frameRate);
          else playback.stepFrames(1, studio.playback.frameRate);
          break;
        case "Home":
          event.preventDefault();
          playback.goToStart();
          break;
        case "End":
          event.preventDefault();
          playback.goToEnd();
          break;
        case "a":
          cycleClip(-1);
          break;
        case "d":
          cycleClip(1);
          break;
        case "r":
          event.preventDefault();
          emitAppEvent("camera:reset-angle");
          break;
        case "f":
          event.preventDefault();
          emitAppEvent("camera:reset-distance");
          break;
        default:
          break;
      }
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, []);

  const leftStyle = ui.leftCollapsed ? undefined : { width: ui.leftWidth };
  const rightStyle = ui.rightCollapsed ? undefined : { width: ui.rightWidth };

  return (
    <div className="app">
      <TopBar />
      <div className="workspace">
        <aside
          className={"panel panel--left" + (ui.leftCollapsed ? " panel--collapsed" : "")}
          style={leftStyle}
          aria-label={t("shell-left-panel")}
        >
          {ui.leftCollapsed ? (
            <button type="button" className="panel-collapse-rail" onClick={() => useStudioStore.getState().toggleLeftPanel()}>
              <ChevronRightIcon /> {t("shell-expand-debug")}
            </button>
          ) : (
            <>
              <DebugPanel />
            </>
          )}
        </aside>
        {!ui.leftCollapsed && (
          <Splitter
            orientation="vertical"
            label={t("shell-resize-left")}
            onDrag={(delta) => useStudioStore.getState().setLeftWidth(useStudioStore.getState().ui.leftWidth + delta)}
            onNudge={(delta) => useStudioStore.getState().setLeftWidth(useStudioStore.getState().ui.leftWidth + delta)}
          />
        )}
        <main className="viewport-area" aria-label={t("shell-viewport")}>
          <Viewport />
        </main>
        {!ui.rightCollapsed && (
          <Splitter
            orientation="vertical"
            label={t("shell-resize-right")}
            onDrag={(delta) => useStudioStore.getState().setRightWidth(useStudioStore.getState().ui.rightWidth - delta)}
            onNudge={(delta) => useStudioStore.getState().setRightWidth(useStudioStore.getState().ui.rightWidth - delta)}
          />
        )}
        <aside
          className={"panel panel--right" + (ui.rightCollapsed ? " panel--collapsed" : "")}
          style={rightStyle}
          aria-label={t("shell-right-panel")}
        >
          {ui.rightCollapsed ? (
            <button type="button" className="panel-collapse-rail" onClick={() => useStudioStore.getState().toggleRightPanel()}>
              <ChevronLeftIcon /> {t("shell-expand-parameters")}
            </button>
          ) : (
            <ParameterPanel />
          )}
        </aside>
      </div>
      {!ui.timelineCollapsed && (
        <div className="timeline-dock" style={{ height: ui.timelineHeight }}>
          <Splitter
            orientation="horizontal"
            label={t("shell-resize-timeline")}
            onDrag={(delta) => useStudioStore.getState().setTimelineHeight(useStudioStore.getState().ui.timelineHeight - delta)}
            onNudge={(delta) => useStudioStore.getState().setTimelineHeight(useStudioStore.getState().ui.timelineHeight - delta)}
          />
          <div className="timeline-area">
            <Timeline />
          </div>
        </div>
      )}
      {!webgl && (
        <div className="webgl-banner" role="alert">
          <strong>{t("shell-webgl-title")}</strong> {t("shell-webgl-body")}
        </div>
      )}
      <StatusBar />
      <NotificationHost />
      <StartDialog />
      <HelpDialog />
      <LogDialog />
      <NewArchiveDialog />
      {!booted && <div className="boot-veil">{t("shell-booting")}</div>}
    </div>
  );
}