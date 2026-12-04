import { useStudioStore } from "./studioStore";
import { scheduleAnalysis } from "../core/analysis/runner";
import { applyUnitScaleToAsset, applyUpAxisToAsset } from "../core/assets/importFlow";
import { playbackController } from "../core/animation/playbackController";
import { t } from "../i18n";

/** Analysis inputs reduced to a comparable signature. */
function analysisSignature(): string {
  const state = useStudioStore.getState();
  return JSON.stringify([
    state.asset.meta?.fingerprint ?? null,
    state.clip.name,
    state.clip.role,
    state.clip.name === null ? null : (state.clipLoopOverrides[state.clip.name] ?? null),
    state.rig.mapping,
    state.rig.sole,
    state.settings,
    state.design.foot,
    state.profile.character.mass,
    state.tuning.slipLimitM,
  ]);
}

function playbackSignature(): string {
  const state = useStudioStore.getState();
  return JSON.stringify([state.playback, state.preview, state.settings.rootMotionMode]);
}

/**
 * Install the studio effects: boot restore, analysis scheduling, playback configuration, and
 * debounced autosave. Returns a disposer used by tests and hot reload.
 */
export function installEffects(): () => void {
  const restorers: Array<() => void> = [];

  useStudioStore.getState().restoreSavedSession();

  let previousAnalysis = analysisSignature();
  let previousPlayback = playbackSignature();
    let autosaveTimer: number | null = null;

  const configureController = (): void => {
    const state = useStudioStore.getState();
    playbackController.configure({
      speed: state.playback.speed * state.preview.clipPlaybackScale,
      direction: state.playback.direction,
      loopMode: state.playback.loopMode,
      rootMotionMode: state.settings.rootMotionMode,
      rootMotionScale: state.preview.rootMotionScale,
      pelvisOffsetM: state.preview.pelvisOffsetM,
    });
  };
  configureController();

  const scheduleAutosave = (): void => {
    if (autosaveTimer !== null) window.clearTimeout(autosaveTimer);
    autosaveTimer = window.setTimeout(() => {
      autosaveTimer = null;
      const state = useStudioStore.getState();
      if (!state.persistence.dirty) return;
      const result = state.saveCurrentArchive();
      if (!result.ok) {
        state.setPersistenceError(result.message ?? t("store-error-autosave"));
      }
    }, 900);
  };

  let previousUnitScale = useStudioStore.getState().settings.unitScale;
  let previousUpAxis = useStudioStore.getState().settings.upAxis;

  const unsubscribe = useStudioStore.subscribe((state) => {
    if (state.settings.unitScale !== previousUnitScale) {
      previousUnitScale = state.settings.unitScale;
      const applied = applyUnitScaleToAsset(state.settings.unitScale);
      if (applied) {
        state.log("info", "settings", t("store-log-unit-scale", { scale: state.settings.unitScale }));
      }
    }
    if (state.settings.upAxis !== previousUpAxis) {
      previousUpAxis = state.settings.upAxis;
      const applied = applyUpAxisToAsset(state.settings.upAxis);
      if (applied) {
        state.log("info", "settings", t("store-log-up-axis", { axis: state.settings.upAxis }));
      }
    }
    const nextAnalysis = analysisSignature();
    if (nextAnalysis !== previousAnalysis) {
      previousAnalysis = nextAnalysis;
      if (state.analysis.status === "ready") state.analysisMarkExpired();
      scheduleAnalysis();
    }
    const nextPlayback = playbackSignature();
    if (nextPlayback !== previousPlayback) {
      previousPlayback = nextPlayback;
      configureController();
    }
    if (state.persistence.dirty) scheduleAutosave();
  });
  restorers.push(unsubscribe);

  if (useStudioStore.getState().asset.meta !== null) scheduleAnalysis();

  return () => {
    for (const restore of restorers) restore();
    if (autosaveTimer !== null) window.clearTimeout(autosaveTimer);
  };
}
