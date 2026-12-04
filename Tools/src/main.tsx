import { StrictMode } from "react";
import { createRoot } from "react-dom/client";
import "./styles/tokens.css";
import "./styles/base.css";
import "./styles/layout.css";
import "./styles/shell.css";
import "./styles/viewport.css";
import { App } from "./App";
import { ErrorBoundary } from "./components/shell/ErrorBoundary";
import { useStudioStore } from "./state/studioStore";
import { usePlaybackStore } from "./state/playbackStore";
import { playbackController } from "./core/animation/playbackController";
import { StudioI18nProvider } from "./i18n/react";
import { t } from "./i18n";

/** Probe WebGL 2 once. The preview shows a clear fallback when it is missing. */
function detectWebgl2(): boolean {
  try {
    const canvas = document.createElement("canvas");
    const context = canvas.getContext("webgl2");
    return context !== null;
  } catch {
    return false;
  }
}

const container = document.getElementById("root");
if (container === null) throw new Error(t("app-missing-root"));

useStudioStore.getState().setWebglAvailable(detectWebgl2());

// Dev-only inspection hook. End-to-end tests read store state from it; production builds drop it.
if (import.meta.env.DEV) {
  (window as unknown as { __studio?: unknown }).__studio = {
    getState: () => useStudioStore.getState(),
    getPlaybackState: () => usePlaybackStore.getState(),
    // The preview translates the holder instead of scrolling the floor, so tests need its exact
    // world position to check that an authored impulse moves the CBL replay.
    getPreviewMotion: () => ({
      holder: playbackController.holder.position.toArray() as [number, number, number],
      absoluteTime: playbackController.getAbsoluteTime(),
    }),
  };
}

const root = createRoot(container);
root.render(
  <StrictMode>
    <ErrorBoundary>
      <StudioI18nProvider>
        <App />
      </StudioI18nProvider>
    </ErrorBoundary>
  </StrictMode>,
);

document.getElementById("boot")?.remove();
