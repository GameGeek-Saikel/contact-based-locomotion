import { create } from "zustand";
import { immer } from "zustand/middleware/immer";
import type { AssetAssociation, AssetMeta, ClipInfo, ImportError, LoadProgress, MissingDependency } from "../types/asset";
import type { ClipRole, Foot, LogCategory, LogLevel, NoticeLevel } from "../types/common";
import type { AnalysisResult, AnalysisProgress, ClipLoopMode } from "../types/analysis";
import type { BoneSlot, RigMapping, SoleReport } from "../types/rig";
import type {
  AnalysisSettings,
  DesignReferences,
  PlaybackSettings,
  PreviewSettings,
  TuningSettings,
} from "../types/settings";
import {
  createDefaultAnalysisSettings,
  createDefaultDesignReferences,
  createDefaultPlaybackSettings,
  createDefaultPreviewSettings,
  createDefaultTuningSettings,
} from "../types/settings";
import type { AnimationProfile, BindingMeasure, ContactSegment, DeliveryShape, LocomotionProfile, Suggestion } from "../types/profile";
import type { SessionSnapshot } from "../types/session";
import type { DebugPreviewKey } from "../types/debug";
import { createDefaultDebugPreviews } from "../types/debug";
import { createDefaultAnimation, createDefaultProfile } from "../core/profile/defaults";
import { createShape } from "../core/profile/shape";
import { findDemoClip, isDemoClip } from "../core/assets/demoClips";
import { createAnimationForClip } from "../core/profile/animationForClip";
import { createDefaultRigMapping, createDefaultSoleReport } from "./defaults";
import { applyParam, normalizeParamValue, validateParamValue, type ParamContext, type ParamAnimationView } from "../core/profile/paramAccess";
import { findParamSpec, type ParamGroupId } from "../core/profile/params";
import { createId, isValidProfileName, nowIso, cloneJson } from "../lib/misc";
import { playbackController } from "../core/animation/playbackController";
import { assetRuntime } from "../core/runtime/assetRuntime";
import {
  ANALYSIS_SETTING_SPECS,
  TUNING_SETTING_SPECS,
  readAnalysisSetting,
  readTuningSetting,
} from "../core/settings/specs";
import {
  buildProfileDocument,
  buildSessionDocument,
  copyTextToClipboard,
  downloadTextFile,
  loadLastSession,
  parseSessionDocument,
  profileFileName,
  readTextFile,
  saveAssetSession,
  saveLastSession,
  writeTextToFileHandle,
} from "../core/session/service";
import type { WritableFileHandle } from "../core/session/service";
import {
  archiveUntitledName,
  archiveFileName,
  isUntitledArchiveName,
  defaultArchiveName,
  deleteStoredArchive,
  listArchives,
  normalizeArchiveName,
  purgeStaleArchives,
  readActiveArchiveId,
  readArchive,
  renameStoredArchive,
  uniqueArchiveName,
  writeActiveArchiveId,
  writeStoredArchive,
} from "../core/session/archive";
import type { ArchiveSummary } from "../core/session/archive";
import { parseProfileToml, mergeParsedProfile } from "../core/profile/toml";
import { evaluateLoadChecks } from "../core/profile/checks";
import { t } from "../i18n";

/** Debug panel tabs. The run log lives in its own dialog, opened from the help menu. */
export type LeftTab = "generate" | "analysis" | "settings";

/** Parameter panel tabs. */
export type RightTab = "params" | "exports";

/** One log row. */
export interface LogEntry {
  id: string;
  time: string;
  level: LogLevel;
  category: LogCategory;
  message: string;
}

/** One app-level notification. */
export interface AppNotice {
  id: string;
  level: NoticeLevel;
  message: string;
  detail?: string;
}

/** Asset slice. */
export interface AssetSlice {
  status: "empty" | "loading" | "ready" | "error";
  meta: AssetMeta | null;
  progress: LoadProgress | null;
  error: ImportError | null;
  missing: MissingDependency[];
  warnings: string[];
  /** Supplemental animation packs merged onto the primary asset. */
  associations: AssetAssociation[];
}

/** Clip slice. */
export interface ClipSlice {
  name: string | null;
  index: number;
  duration: number;
  role: ClipRole;
  /** True for loop clips; false for one-shot transitions such as Sprint_Enter. */
  loop: boolean;
}

/** Analysis slice. */
export interface AnalysisSlice {
  status: "idle" | "running" | "ready" | "expired" | "failed";
  progress: AnalysisProgress | null;
  result: AnalysisResult | null;
  error: string | null;
  requestId: number;
  startedAt: number | null;
  elapsedMs: number | null;
}

/** Rig slice. */
export interface RigSlice {
  mapping: RigMapping;
  sole: SoleReport;
  /** Sole estimate measured when the asset loaded; the reset target for the fallback offsets. */
  soleBaseline: SoleReport;
  missingBones: BoneSlot[];
}

/** Persistence slice. */
export interface PersistenceSlice {
  savedFingerprint: string | null;
  savedAt: string | null;
  restored: boolean;
  dirty: boolean;
  lastError: string | null;
}

/** Export slice. */
export interface ExportSlice {
  lastExportAt: string | null;
  lastExportName: string | null;
  message: string | null;
}

/** Parameter generation run. The left panel locks its list while a run is active. */
export interface GenerationSlice {
  status: "idle" | "running";
  /** Animations finished so far. */
  completed: number;
  /** Animations requested by the current run. */
  total: number;
  /** Animation currently being generated, or null between animations. */
  currentAnimId: string | null;
}

/** Active named archive and the local archive list. */
export interface ArchiveSlice {
  id: string | null;
  /** File name shown in the header and used for downloads. */
  name: string;
  /** Fingerprint of the asset stored in the active archive, if any. */
  assetFingerprint: string | null;
  entries: ArchiveSummary[];
}

/** UI slice. */
export interface UiSlice {
  leftWidth: number;
  rightWidth: number;
  /** Width of the timeline animation rail, CSS pixels. */
  railWidth: number;
  timelineHeight: number;
  leftCollapsed: boolean;
  rightCollapsed: boolean;
  timelineCollapsed: boolean;
  leftTab: LeftTab;
  rightTab: RightTab;
  /** Enabled debug previews; unchecking every entry hides all debug geometry. */
  debugPreviews: Record<DebugPreviewKey, boolean>;
  /** Whether the debug preview dock shows the full option list. */
  debugBarExpanded: boolean;
  /** Open archive manager dialog: null when closed. */
  archiveDialogMode: "open" | "saveAs" | null;
  /** Open help section: null when closed. */
  helpSection: "shortcuts" | "guide" | "about" | null;
  /** Whether the run log dialog is open. */
  logOpen: boolean;
  /** Ask whether to save before starting a new archive. */
  newArchivePrompt: boolean;
}

/** Everything the studio owns. Runtime Three.js objects live in core/runtime. */
export interface StudioState {
  webglAvailable: boolean;
  booted: boolean;
  asset: AssetSlice;
  clip: ClipSlice;
  analysis: AnalysisSlice;
  rig: RigSlice;
  settings: AnalysisSettings;
  tuning: TuningSettings;
  preview: PreviewSettings;
  playback: PlaybackSettings;
  design: DesignReferences;
  profile: LocomotionProfile;
  /** Animation row that owns the active animation clip. */
  activeAnimationId: string | null;
  /** Animation ids the designer chose to include in the next TOML export. */
  exportSelection: string[];
  /** Clip names the designer chose to generate parameters for; independent of the export range. */
  generateSelection: string[];
  /** Manual loop/one-shot corrections keyed by clip name. A missing key means automatic. */
  clipLoopOverrides: Record<string, ClipLoopMode>;
  generation: GenerationSlice;
  ui: UiSlice;
  logs: LogEntry[];
  notices: AppNotice[];
  persistence: PersistenceSlice;
  exportInfo: ExportSlice;
  archive: ArchiveSlice;
}

/** Result of a store action that can fail with a message for the UI. */
export interface ActionResult {
  ok: boolean;
  message?: string;
}

/** Every action the UI and the effects layer can call. */
export interface StudioActions {
  log: (level: LogLevel, category: LogCategory, message: string) => void;
  notice: (level: NoticeLevel, message: string, detail?: string) => void;
  dismissNotice: (id: string) => void;
  clearLogs: () => void;
  setWebglAvailable: (available: boolean) => void;
  setBooted: (booted: boolean) => void;
  setLeftWidth: (width: number) => void;
  setRightWidth: (width: number) => void;
  setRailWidth: (width: number) => void;
  setTimelineHeight: (height: number) => void;
  toggleLeftPanel: () => void;
  toggleRightPanel: () => void;
  toggleTimeline: () => void;
  /** Restore the default panel widths, heights, visibility, and tabs. */
  resetWindowLayout: () => void;
  setLeftTab: (tab: LeftTab) => void;
  setRightTab: (tab: RightTab) => void;
  toggleDebugPreview: (key: DebugPreviewKey) => void;
  setDebugBarExpanded: (expanded: boolean) => void;
  toggleDebugBar: () => void;
  openArchiveDialog: (mode: "open" | "saveAs") => void;
  closeArchiveDialog: () => void;
  openHelp: (section: "shortcuts" | "guide" | "about") => void;
  closeHelp: () => void;
  openLog: () => void;
  closeLog: () => void;
  /** Prompt for a save decision when the current archive has unsaved changes. */
  requestNewArchive: () => void;
  /** Reset the editable profile and settings, keeping the current asset. */
  newArchive: () => void;
  dismissNewArchivePrompt: () => void;
  assetLoadingStarted: (fileNames: string[]) => void;
  assetLoadProgress: (progress: LoadProgress) => void;
  assetReady: (meta: AssetMeta, associations?: AssetAssociation[]) => void;
  assetFailed: (error: ImportError) => void;
  assetMissingDependencies: (missing: MissingDependency[]) => void;
  assetCleared: () => void;
  /** Update the meta and supplemental pack list after an association changes. */
  assetAssociationsUpdated: (meta: AssetMeta, associations: AssetAssociation[]) => void;
  /** Remove the primary asset and every associated animation pack. */
  removeCurrentAsset: () => void;
  setAssetAppliedUnitScale: (scale: number) => void;
  setAssetSourceUpAxis: (axis: AssetMeta["sourceUpAxis"]) => void;
  setActiveClip: (name: string | null, index: number, duration: number) => void;
  setClipRole: (role: ClipRole) => void;
  /** Correct the loop classification of the current clip; "auto" removes the manual override. */
  setClipLoopOverride: (mode: "auto" | ClipLoopMode) => void;
  analysisStarted: (requestId: number) => void;
  analysisProgressUpdate: (progress: AnalysisProgress) => void;
  analysisSucceeded: (requestId: number, result: AnalysisResult) => void;
  analysisFailed: (requestId: number, message: string) => void;
  analysisMarkExpired: () => void;
  setRigMapping: (mapping: RigMapping) => void;
  setBoneSlot: (slot: BoneSlot, boneName: string | null) => void;
  setSoleReport: (sole: SoleReport) => void;
  setSoleOffset: (foot: Foot, offsetM: number) => void;
  /** Restore one foot fallback offset to the value measured at import. */
  resetSoleOffset: (foot: Foot) => void;
  updateAnalysisSetting: (id: string, value: number) => ActionResult;
  updateTuning: (id: string, value: number) => ActionResult;
  updatePreview: (patch: Partial<PreviewSettings>) => void;
  updatePlayback: (patch: Partial<PlaybackSettings>) => void;
  updateDesign: (patch: Partial<DesignReferences>) => void;
  updateProfileParam: (specId: string, context: ParamContext, value: number) => ActionResult;
  resetParamGroup: (group: ParamGroupId) => void;
  /** Reset authored parameters before a different asset brings its own profile. Import flow only. */
  resetParametersForNewAsset: () => void;
  /** Replace the signed delivery shape of one contact row. */
  setContactShape: (animationId: string, contactId: string, shape: DeliveryShape) => void;
  /** Replace the animation list, preserving matching animation ids. */
  replaceAnimations: (animations: AnimationProfile[]) => void;
  /**
   * Write generated contacts and binding measures into one animation, creating its row when absent.
   * The loop mode comes from the analysis that produced the rows; omit it to keep the row default.
   */
  applyGeneratedAnimation: (
    animId: string,
    contacts: ContactSegment[],
    binding: BindingMeasure,
    loopMode?: ClipLoopMode,
  ) => void;
  /** Select or create the animation row that owns a clip; used when an asset first shows a clip. */
  syncAnimationForClip: (clipName: string) => void;
  /** Select the existing animation row for a clip without creating parameters. */
  selectAnimationForClip: (clipName: string) => void;
  /** Add or remove an animation from the next TOML export. */
  toggleExportAnimation: (animationId: string) => void;
  setExportSelection: (animationIds: string[]) => void;
  /** Add or remove a clip from the next parameter generation. */
  toggleGenerateClip: (clipName: string) => void;
  setGenerateSelection: (clipNames: string[]) => void;
  /** Start a parameter generation run over the given animation count. */
  beginGeneration: (total: number) => void;
  /** Record one finished animation and the next one being processed. */
  reportGenerationProgress: (completed: number, currentAnimId: string | null) => void;
  /** Clear the generation run after it finishes or the designer cancels it. */
  endGeneration: () => void;
  addExternal: () => void;
  removeExternal: (externalId: string) => void;
  /** Replace the non-negative delivery shape of one external preset. */
  setExternalShape: (externalId: string, shape: DeliveryShape) => void;
  renameExternal: (externalId: string, name: string) => ActionResult;
  adoptSuggestion: (suggestion: Suggestion) => ActionResult;
  applySessionSnapshot: (snapshot: SessionSnapshot) => void;
  markDirty: () => void;
  markSaved: (fingerprint: string | null) => void;
  setPersistenceError: (message: string | null) => void;
  /** Restore the active archive, the newest archive, or migrate the previous autosave. */
  restoreSavedSession: () => void;
  /** Point a freshly imported asset at its own archive without touching the previous one. */
  ensureArchiveForAsset: (fingerprint: string, assetName: string) => void;
  /** Write the current snapshot into the active archive, creating one when needed. */
  saveCurrentArchive: () => ActionResult;
  /** Write the current snapshot into a new named archive and make it active. */
  saveArchiveAs: (name: string) => ActionResult;
  /** Load an archive and make it active. */
  openArchive: (id: string) => ActionResult;
  /** Rename an archive; the active header follows when it is the open one. */
  renameArchive: (id: string, name: string) => ActionResult;
  /** Delete an archive; deleting the open one leaves the in-memory data untouched. */
  deleteArchive: (id: string) => ActionResult;
  /** Download the current state as one archive JSON file. */
  exportArchiveFile: () => void;
  exportProfileToml: () => void;
  /** Write the profile into a save-picker handle and record the chosen file name. */
  exportProfileToFileHandle: (handle: WritableFileHandle) => Promise<ActionResult>;
  copyProfileToml: () => Promise<ActionResult>;
  exportSessionJson: () => void;
  copySessionJson: () => Promise<ActionResult>;
  importSessionFile: (file: File) => Promise<ActionResult>;
  importProfileFile: (file: File) => Promise<ActionResult>;
  clearLocalData: () => void;
  /** Rebuild the locale-dependent default labels after a language switch. */
  refreshLocale: () => void;
  setExportMessage: (message: string | null) => void;
}

/** Default width shared by both side panels and the timeline animation rail, CSS pixels. */
const DEFAULT_COLUMN_WIDTH = 360;

function createInitialState(): StudioState {
  return {
    webglAvailable: true,
    booted: false,
    asset: { status: "empty", meta: null, progress: null, error: null, missing: [], warnings: [], associations: [] },
    clip: { name: null, index: -1, duration: 0, role: "custom", loop: true },
    analysis: { status: "idle", progress: null, result: null, error: null, requestId: 0, startedAt: null, elapsedMs: null },
    rig: { mapping: createDefaultRigMapping(), sole: createDefaultSoleReport(), soleBaseline: createDefaultSoleReport(), missingBones: ["root", "leftFoot", "rightFoot"] },
    settings: createDefaultAnalysisSettings(),
    tuning: createDefaultTuningSettings(),
    preview: createDefaultPreviewSettings(),
    playback: createDefaultPlaybackSettings(),
    design: createDefaultDesignReferences(),
    profile: createDefaultProfile(),
    activeAnimationId: null,
    exportSelection: [],
    generateSelection: [],
    clipLoopOverrides: {},
    generation: { status: "idle", completed: 0, total: 0, currentAnimId: null },
    ui: {
      leftWidth: DEFAULT_COLUMN_WIDTH,
      rightWidth: DEFAULT_COLUMN_WIDTH,
      railWidth: DEFAULT_COLUMN_WIDTH,
      timelineHeight: 315,
      leftCollapsed: false,
      rightCollapsed: false,
      timelineCollapsed: false,
      leftTab: "generate",
      rightTab: "params",
      debugPreviews: createDefaultDebugPreviews(),
      debugBarExpanded: false,
      archiveDialogMode: null,
      helpSection: null,
      logOpen: false,
      newArchivePrompt: false,
    },
    logs: [],
    notices: [],
    persistence: { savedFingerprint: null, savedAt: null, restored: false, dirty: false, lastError: null },
    exportInfo: { lastExportAt: null, lastExportName: null, message: null },
    archive: { id: null, name: archiveUntitledName(), assetFingerprint: null, entries: [] },
  };
}

/** Convert a numeric setting value to the typed analysis setting. */
function applyAnalysisSetting(settings: AnalysisSettings, id: string, value: number): void {
  switch (id) {
    case "gravityMps2": settings.gravityMps2 = value; return;
    case "contactHeightToleranceM": settings.contactHeightToleranceM = value; return;
    case "penetrationToleranceM": settings.penetrationToleranceM = value; return;
    case "contactMinFrames": settings.contactMinFrames = Math.round(value); return;
    case "contactExitFactor": settings.contactExitFactor = value; return;
    case "contactMode": settings.contactMode = value === 0 ? "both" : "any"; return;
    case "sampleRateHz": settings.sampleRateHz = Math.round(value); return;
    case "smoothingFrames": settings.smoothingFrames = Math.round(value); return;
    case "slipThresholdM": settings.slipThresholdM = value; return;
    case "unitScale": settings.unitScale = value; return;
    case "upAxis": settings.upAxis = value === 0 ? "Y" : "Z"; return;
    case "rootMotionMode":
      settings.rootMotionMode = value === 0 ? "auto" : value === 1 ? "root-motion" : "in-place";
      return;
    default: return;
  }
}

function validateSettingValue(min: number, max: number, integer: boolean | undefined, value: number): string | null {
  if (!Number.isFinite(value)) return t("store-error-finite");
  if (value < min || value > max) return t("store-error-range", { min, max });
  if (integer === true && !Number.isInteger(value)) return t("store-error-integer");
  return null;
}

/** Export only the animations the designer checked in the export tab. */
function profileForExport(profile: LocomotionProfile, selection: readonly string[]): LocomotionProfile | null {
  const ids = new Set(selection);
  const animations = profile.animations.filter((animation) => ids.has(animation.id));
  if (animations.length === 0) return null;
  return { ...profile, animations };
}

/** Drop clip names the loaded asset no longer provides. */
function syncGenerateSelection(state: StudioState): void {
  const known = new Set(state.asset.meta?.clips.map((clip) => clip.name) ?? []);
  state.generateSelection = state.generateSelection.filter((name) => known.has(name));
}

/** Clips selected for a newly loaded asset: the demo set when present, otherwise every clip. */
function defaultGenerateSelection(clips: readonly ClipInfo[]): string[] {
  const demo = clips.filter((clip) => isDemoClip(clip.name));
  return (demo.length > 0 ? demo : clips).map((clip) => clip.name);
}

const MAX_LOGS = 400;

export const useStudioStore = create<StudioState & StudioActions>()(
  immer((set, get) => ({
    ...createInitialState(),
    log: (level, category, message) => {
      set((state) => {
        state.logs.push({ id: createId("log"), time: nowIso(), level, category, message });
        if (state.logs.length > MAX_LOGS) state.logs.splice(0, state.logs.length - MAX_LOGS);
      });
    },
    notice: (level, message, detail) => {
      set((state) => {
        const entry: AppNotice = { id: createId("notice"), level, message };
        if (detail !== undefined) entry.detail = detail;
        state.notices.push(entry);
        if (state.notices.length > 6) state.notices.shift();
      });
    },
    dismissNotice: (id) => {
      set((state) => {
        state.notices = state.notices.filter((entry) => entry.id !== id);
      });
    },
    clearLogs: () => { set((state) => { state.logs = []; }); },
    setWebglAvailable: (available) => { set((state) => { state.webglAvailable = available; }); },
    setBooted: (booted) => { set((state) => { state.booted = booted; }); },
    setLeftWidth: (width) => { set((state) => { state.ui.leftWidth = Math.min(620, Math.max(260, width)); }); },
    setRightWidth: (width) => { set((state) => { state.ui.rightWidth = Math.min(680, Math.max(300, width)); }); },
    setRailWidth: (width) => { set((state) => { state.ui.railWidth = Math.min(460, Math.max(160, width)); }); },
    setTimelineHeight: (height) => { set((state) => { state.ui.timelineHeight = Math.min(600, Math.max(150, height)); }); },
    toggleLeftPanel: () => { set((state) => { state.ui.leftCollapsed = !state.ui.leftCollapsed; }); },
    toggleRightPanel: () => { set((state) => { state.ui.rightCollapsed = !state.ui.rightCollapsed; }); },
    setLeftTab: (tab) => { set((state) => { state.ui.leftTab = tab; }); },
    setRightTab: (tab) => { set((state) => { state.ui.rightTab = tab; }); },
    toggleDebugPreview: (key) => { set((state) => { state.ui.debugPreviews[key] = !state.ui.debugPreviews[key]; }); },
    setDebugBarExpanded: (expanded) => { set((state) => { state.ui.debugBarExpanded = expanded; }); },
    toggleDebugBar: () => { set((state) => { state.ui.debugBarExpanded = !state.ui.debugBarExpanded; }); },
    toggleTimeline: () => { set((state) => { state.ui.timelineCollapsed = !state.ui.timelineCollapsed; }); },
    resetWindowLayout: () => {
      set((state) => {
        state.ui.leftWidth = DEFAULT_COLUMN_WIDTH;
        state.ui.rightWidth = DEFAULT_COLUMN_WIDTH;
        state.ui.railWidth = DEFAULT_COLUMN_WIDTH;
        state.ui.timelineHeight = 315;
        state.ui.leftCollapsed = false;
        state.ui.rightCollapsed = false;
        state.ui.timelineCollapsed = false;
        state.ui.leftTab = "generate";
        state.ui.rightTab = "params";
        state.ui.debugBarExpanded = false;
        state.ui.logOpen = false;
      });
    },
    openArchiveDialog: (mode) => { set((state) => { state.ui.archiveDialogMode = mode; }); },
    closeArchiveDialog: () => { set((state) => { state.ui.archiveDialogMode = null; }); },
    openHelp: (section) => { set((state) => { state.ui.helpSection = section; }); },
    closeHelp: () => { set((state) => { state.ui.helpSection = null; }); },
    openLog: () => { set((state) => { state.ui.logOpen = true; }); },
    closeLog: () => { set((state) => { state.ui.logOpen = false; }); },
    requestNewArchive: () => {
      if (get().persistence.dirty) {
        set((state) => { state.ui.newArchivePrompt = true; });
        return;
      }
      get().newArchive();
    },
    newArchive: () => {
      set((state) => {
        const previousSettings = state.settings;
        state.profile = createDefaultProfile();
        // Unit and axis are properties of the loaded asset, not of the archive.
        state.settings = {
          ...createDefaultAnalysisSettings(),
          unitScale: previousSettings.unitScale,
          upAxis: previousSettings.upAxis,
        };
        state.tuning = createDefaultTuningSettings();
        state.preview = createDefaultPreviewSettings();
        state.playback = createDefaultPlaybackSettings();
        state.design = createDefaultDesignReferences();
        state.exportSelection = [];
        state.clipLoopOverrides = {};
        state.generation = { status: "idle", completed: 0, total: 0, currentAnimId: null };
        state.activeAnimationId = null;
        state.archive = {
          id: null,
          name: archiveUntitledName(),
          assetFingerprint: state.asset.meta?.fingerprint ?? null,
          entries: listArchives(),
        };
        state.persistence = { savedFingerprint: null, savedAt: null, restored: false, dirty: false, lastError: null };
        state.exportInfo = { lastExportAt: null, lastExportName: null, message: null };
        state.ui.newArchivePrompt = false;
      });
      get().log("info", "persistence", t("store-log-new-archive"));
    },
    dismissNewArchivePrompt: () => { set((state) => { state.ui.newArchivePrompt = false; }); },
    assetLoadingStarted: (fileNames) => {
      set((state) => {
        state.asset.status = "loading";
        state.asset.progress = { phase: "reading", file: fileNames[0] ?? "", loadedBytes: 0, totalBytes: 0, ratio: 0 };
        state.asset.error = null;
        state.asset.missing = [];
      });
    },
    assetLoadProgress: (progress) => { set((state) => { state.asset.progress = progress; }); },
    assetReady: (meta, associations = []) => {
      set((state) => {
        const changedAsset = state.asset.meta?.fingerprint !== meta.fingerprint;
        state.asset.status = "ready";
        state.asset.meta = meta;
        state.asset.progress = null;
        state.asset.error = null;
        state.asset.missing = [];
        state.asset.associations = cloneJson(associations);
        if (changedAsset) {
          state.generateSelection = defaultGenerateSelection(meta.clips);
        } else {
          syncGenerateSelection(state);
        }
        state.analysis = { status: "idle", progress: null, result: null, error: null, requestId: state.analysis.requestId, startedAt: null, elapsedMs: null };
      });
    },
    assetFailed: (error) => {
      set((state) => {
        state.asset.status = state.asset.meta === null ? "error" : "ready";
        state.asset.error = error;
        state.asset.progress = null;
        state.asset.missing = error.missing ?? [];
      });
    },
    assetMissingDependencies: (missing) => {
      set((state) => { state.asset.missing = missing; });
    },
    setAssetAppliedUnitScale: (scale) => {
      set((state) => {
        if (state.asset.meta !== null) state.asset.meta.appliedUnitScale = scale;
      });
    },
    setAssetSourceUpAxis: (axis) => {
      set((state) => {
        if (state.asset.meta !== null) state.asset.meta.sourceUpAxis = axis;
      });
    },
    assetCleared: () => {
      set((state) => {
        state.asset = { status: "empty", meta: null, progress: null, error: null, missing: [], warnings: [], associations: [] };
        state.generateSelection = [];
        state.clipLoopOverrides = {};
        state.generation = { status: "idle", completed: 0, total: 0, currentAnimId: null };
        state.clip = { name: null, index: -1, duration: 0, role: "custom", loop: true };
        state.analysis = { status: "idle", progress: null, result: null, error: null, requestId: state.analysis.requestId + 1, startedAt: null, elapsedMs: null };
        state.rig = { mapping: createDefaultRigMapping(), sole: createDefaultSoleReport(), soleBaseline: createDefaultSoleReport(), missingBones: ["root", "leftFoot", "rightFoot"] };
      });
    },
    assetAssociationsUpdated: (meta, associations) => {
      set((state) => {
        state.asset.meta = meta;
        state.asset.associations = cloneJson(associations);
        state.asset.progress = null;
        state.asset.error = null;
        syncGenerateSelection(state);
      });
    },
    removeCurrentAsset: () => {
      playbackController.detachAsset();
      assetRuntime.disposeAll();
      get().assetCleared();
      get().notice("info", t("store-notice-asset-removed"));
      get().log("info", "asset", t("store-log-asset-removed"));
    },
    setActiveClip: (name, index, duration) => {
      set((state) => {
        state.clip.name = name;
        state.clip.index = index;
        state.clip.duration = duration;
        const override = name === null ? undefined : state.clipLoopOverrides[name];
        // A manual correction wins. Otherwise the demo binding is only the provisional state;
        // the sampler's classifier replaces it as soon as the analysis finishes.
        state.clip.loop = name === null
          ? true
          : override !== undefined
            ? override === "loop"
            : (findDemoClip(name)?.loop ?? true);
        // One-shot transitions must not loop back into themselves.
        state.playback.loopMode = state.clip.loop ? "loop" : "once";
      });
    },
    setClipRole: (role) => { set((state) => { state.clip.role = role; }); },
    setClipLoopOverride: (mode) => {
      set((state) => {
        const name = state.clip.name;
        if (name === null) return;
        if (mode === "auto") delete state.clipLoopOverrides[name];
        else state.clipLoopOverrides[name] = mode;
        const effective = mode === "auto"
          ? state.analysis.result?.clipName === name
            ? state.analysis.result.loop.autoMode === "loop"
            : (findDemoClip(name)?.loop ?? true)
          : mode === "loop";
        state.clip.loop = effective;
        // The preview follows the correction immediately; the debounced analysis then rebuilds
        // the contacts and metrics with the new mode.
        state.playback.loopMode = effective ? "loop" : "once";
        state.persistence.dirty = true;
        if (state.analysis.status === "ready") state.analysis.status = "expired";
      });
    },
    analysisStarted: (requestId) => {
      set((state) => {
        state.analysis.status = "running";
        state.analysis.requestId = requestId;
        state.analysis.progress = { phase: "preparing", ratio: 0, message: t("store-analysis-preparing") };
        state.analysis.error = null;
        state.analysis.startedAt = Date.now();
        state.analysis.elapsedMs = null;
      });
    },
    analysisProgressUpdate: (progress) => { set((state) => { state.analysis.progress = progress; }); },
    analysisSucceeded: (requestId, result) => {
      set((state) => {
        if (state.analysis.requestId !== requestId) return;
        state.analysis.status = "ready";
        state.analysis.result = result;
        state.analysis.progress = null;
        state.analysis.error = null;
        state.analysis.elapsedMs = result.timings.totalMs;
        // The profile row drives the cycle-net design check, so it must follow the sampled
        // classification even when the user is previewing a different clip.
        const analyzed = state.profile.animations.find((animation) => animation.animId === result.clipName);
        if (analyzed !== undefined) analyzed.loopMode = result.loop.mode;
        // The sampled motion decides the loop mode. Touch playback only when the classification
        // actually changed, so a re-analysis does not discard a deliberate ping-pong or once choice.
        if (state.clip.name === result.clipName) {
          const nextLoop = result.loop.mode === "loop";
          if (nextLoop !== state.clip.loop) {
            state.clip.loop = nextLoop;
            state.playback.loopMode = nextLoop ? "loop" : "once";
          }
        }
        // The editable sole report stays the source of truth; the run's report is kept on the
        // result so the rig tab can show which method the last run actually used. Overwriting
        // rig.sole here would feed back into the analysis signature and reschedule forever.
        state.rig.missingBones = result.missingBones;
      });
    },
    analysisFailed: (requestId, message) => {
      set((state) => {
        if (state.analysis.requestId !== requestId) return;
        state.analysis.status = "failed";
        state.analysis.error = message;
        state.analysis.progress = null;
        state.analysis.result = null;
      });
    },
    analysisMarkExpired: () => {
      set((state) => {
        if (state.analysis.status === "ready" || state.analysis.status === "failed") {
          state.analysis.status = "expired";
        }
      });
    },
    setRigMapping: (mapping) => {
      set((state) => {
        state.rig.mapping = cloneJson(mapping);
        state.rig.missingBones = (Object.keys(mapping) as BoneSlot[]).filter((slot) => mapping[slot].bone === null);
        state.analysis.status = state.analysis.status === "ready" ? "expired" : state.analysis.status;
      });
    },
    setBoneSlot: (slot, boneName) => {
      set((state) => {
        state.rig.mapping[slot] = {
          bone: boneName,
          confidence: boneName === null ? "low" : "high",
          source: boneName === null ? "unmapped" : "manual",
          reason: boneName === null ? t("store-rig-reason-cleared") : t("store-rig-reason-manual"),
          candidates: boneName === null ? [] : [boneName],
        };
        state.rig.missingBones = (Object.keys(state.rig.mapping) as BoneSlot[]).filter(
          (key) => state.rig.mapping[key].bone === null,
        );
        if (state.analysis.status === "ready") state.analysis.status = "expired";
      });
    },
    setSoleReport: (sole) => {
      set((state) => {
        state.rig.sole = cloneJson(sole);
        state.rig.soleBaseline = cloneJson(sole);
        if (state.analysis.status === "ready") state.analysis.status = "expired";
      });
    },
    setSoleOffset: (foot, offsetM) => {
      set((state) => {
        state.rig.sole[foot].offsetM = offsetM;
        state.persistence.dirty = true;
        if (state.analysis.status === "ready") state.analysis.status = "expired";
      });
    },
    resetSoleOffset: (foot) => {
      set((state) => {
        state.rig.sole[foot].offsetM = state.rig.soleBaseline[foot].offsetM;
        state.persistence.dirty = true;
        if (state.analysis.status === "ready") state.analysis.status = "expired";
      });
    },
    updateAnalysisSetting: (id, value) => {
      const spec = ANALYSIS_SETTING_SPECS.find((entry) => entry.id === id);
      if (spec === undefined) return { ok: false, message: t("store-error-unknown-analysis-setting", { id }) };
      const error = validateSettingValue(spec.min, spec.max, spec.integer, value);
      if (error !== null) return { ok: false, message: error };
      set((state) => {
        applyAnalysisSetting(state.settings, id, value);
        state.persistence.dirty = true;
        if (state.analysis.status === "ready") state.analysis.status = "expired";
      });
      return { ok: true };
    },
    updateTuning: (id, value) => {
      const spec = TUNING_SETTING_SPECS.find((entry) => entry.id === id);
      if (spec === undefined) return { ok: false, message: t("store-error-unknown-tuning", { id }) };
      const error = validateSettingValue(spec.min, spec.max, spec.integer, value);
      if (error !== null) return { ok: false, message: error };
      set((state) => {
        switch (id) {
          case "muStatic": state.tuning.muStatic = value; break;
          case "muKinetic": state.tuning.muKinetic = value; break;
          case "tickRateHz": state.tuning.tickRateHz = Math.round(value); break;
          case "stopSpeedMps": state.tuning.stopSpeedMps = value; break;
          case "maxStepHeightM": state.tuning.maxStepHeightM = value; break;
          case "maxSlopeDeg": state.tuning.maxSlopeDeg = value; break;
          case "slipLimitM": state.tuning.slipLimitM = value; break;
          default: break;
        }
        state.persistence.dirty = true;
      });
      return { ok: true };
    },
    updatePreview: (patch) => { set((state) => { Object.assign(state.preview, patch); state.persistence.dirty = true; }); },
    updatePlayback: (patch) => {
      set((state) => {
        Object.assign(state.playback, patch);
        state.persistence.dirty = true;
      });
      const playback = get().playback;
      playbackController.configure({
        speed: playback.speed * get().preview.clipPlaybackScale,
        direction: playback.direction,
        loopMode: playback.loopMode,
        rootMotionMode: get().settings.rootMotionMode,
        rootMotionScale: get().preview.rootMotionScale,
        pelvisOffsetM: get().preview.pelvisOffsetM,
      });
    },
    updateDesign: (patch) => {
      set((state) => {
        if (patch.gait !== undefined) Object.assign(state.design.gait, patch.gait);
        if (patch.jump !== undefined) Object.assign(state.design.jump, patch.jump);
        if (patch.foot !== undefined) Object.assign(state.design.foot, patch.foot);
        state.persistence.dirty = true;
        if (state.analysis.status === "ready") state.analysis.status = "expired";
      });
    },
    updateProfileParam: (specId, context, value) => {
      const spec = findParamSpec(specId);
      if (spec === undefined) return { ok: false, message: t("store-error-unknown-param", { id: specId }) };
      const error = validateParamValue(spec, value);
      if (error !== null) return { ok: false, message: error };
      const normalized = normalizeParamValue(spec, value);
      let applied = false;
      set((state) => {
        const view = {
          profile: state.profile,
          preview: state.preview,
          design: state.design,
          sole: state.rig.sole,
        } as unknown as ParamAnimationView;
        applied = applyParam(view, specId, context, normalized);
        if (applied) {
          state.persistence.dirty = true;
          // A manual contact edit is authored data from now on. Project-settings changes refresh
          // only untouched automatic rows, so the next analysis cannot overwrite this value.
          if (spec.scope === "profile" && context.animationId !== undefined) {
            const animation = state.profile.animations.find((entry) => entry.id === context.animationId);
            if (animation !== undefined) animation.autoGenerated = false;
          }
          if (spec.scope === "rig" || specId === "foot.leftContactOffsetM" || specId === "foot.rightContactOffsetM") {
            if (state.analysis.status === "ready") state.analysis.status = "expired";
          }
        }
      });
      if (!applied) return { ok: false, message: t("store-error-param-not-writable") };
      if (spec.scope === "preview") {
        const state = get();
        playbackController.configure({
          speed: state.playback.speed * state.preview.clipPlaybackScale,
          direction: state.playback.direction,
          loopMode: state.playback.loopMode,
          rootMotionMode: state.settings.rootMotionMode,
          rootMotionScale: state.preview.rootMotionScale,
          pelvisOffsetM: state.preview.pelvisOffsetM,
        });
      }
      return { ok: true };
    },
    resetParamGroup: (group) => {
      const defaults = createDefaultProfile();
      set((state) => {
        if (group === "character") {
          state.profile.character = cloneJson(defaults.character);
        } else if (group === "external") {
          state.profile.externals = [];
        } else if (group === "animation") {
          for (const animation of state.profile.animations) {
            const template = animation.defaults ?? createDefaultAnimation(animation.animId, animation.role);
            animation.contacts = cloneJson(template.contacts);
            animation.binding = cloneJson(template.binding);
            animation.autoGenerated = template.autoGenerated === true;
          }
        } else if (group === "gait") {
          state.design.gait = createDefaultDesignReferences().gait;
        } else if (group === "jump") {
          state.design.jump = createDefaultDesignReferences().jump;
        } else if (group === "foot") {
          const defaultsDesign = createDefaultDesignReferences();
          state.design.foot = defaultsDesign.foot;
          // Sole points come from the loaded asset, not from a parameter default. Resetting them
          // to the placeholder would sample the ankle and make the preview feet sink.
          state.preview.pelvisOffsetM = 0;
        } else if (group === "preview") {
          const defaultsPreview = createDefaultPreviewSettings();
          state.preview.rootMotionScale = defaultsPreview.rootMotionScale;
          state.preview.clipPlaybackScale = defaultsPreview.clipPlaybackScale;
        }
        state.persistence.dirty = true;
      });
    },
    resetParametersForNewAsset: () => {
      set((state) => {
        // Import replaces the animation list with the new asset clips, so only the parameters that
        // outlive an asset switch need clearing. External presets are programmatic and stay.
        state.profile.character = cloneJson(createDefaultProfile().character);
        state.clipLoopOverrides = {};
        state.design = createDefaultDesignReferences();
        state.preview = createDefaultPreviewSettings();
        // The sole report is measured from the loaded asset; this reset must not replace it with
        // the zero-offset placeholder.
        state.persistence.dirty = true;
      });
    },
    replaceAnimations: (animations) => {
      set((draft) => {
        draft.profile.animations = animations;
        draft.activeAnimationId = animations[0]?.id ?? null;
        draft.exportSelection = animations.map((animation) => animation.id);
        draft.persistence.dirty = true;
      });
    },
    applyGeneratedAnimation: (animId, contacts, binding, loopMode) => {
      set((draft) => {
        let animation = draft.profile.animations.find((entry) => entry.animId === animId);
        if (animation === undefined) {
          animation = createAnimationForClip(animId);
          draft.profile.animations.push(animation);
        }
        if (loopMode !== undefined) animation.loopMode = loopMode;
        animation.contacts = contacts;
        animation.binding = binding;
        animation.autoGenerated = true;
        animation.defaults = {
          contacts: cloneJson(contacts),
          binding: cloneJson(binding),
          autoGenerated: true,
        };
        if (draft.clip.name === animId) draft.activeAnimationId = animation.id;
        draft.persistence.dirty = true;
      });
    },
    syncAnimationForClip: (clipName) => {
      set((draft) => {
        if (clipName.trim().length === 0) {
          draft.activeAnimationId = null;
          return;
        }
        let animation = draft.profile.animations.find((entry) => entry.animId === clipName);
        if (animation === undefined) {
          animation = createAnimationForClip(clipName);
          draft.profile.animations.push(animation);
          if (!draft.exportSelection.includes(animation.id)) draft.exportSelection.push(animation.id);
        }
        // Keep the row loop mode aligned with the known clip classification; the analysis result
        // remains authoritative once it arrives.
        const override = draft.clipLoopOverrides[clipName];
        const demo = findDemoClip(clipName);
        if (override !== undefined) {
          animation.loopMode = override;
        } else if (demo !== null) {
          // A demo one-shot is always once; a demo loop keeps an analysis-authored once
          // classification instead of overwriting it with the catalog baseline.
          if (!demo.loop) animation.loopMode = "once";
          else if (animation.loopMode === undefined) animation.loopMode = "loop";
        }
        draft.activeAnimationId = animation.id;
        draft.persistence.dirty = true;
      });
    },
    selectAnimationForClip: (clipName) => {
      set((draft) => {
        const animation = draft.profile.animations.find((entry) => entry.animId === clipName);
        draft.activeAnimationId = animation?.id ?? null;
      });
    },
    toggleExportAnimation: (animationId) => {
      set((draft) => {
        if (draft.exportSelection.includes(animationId)) {
          draft.exportSelection = draft.exportSelection.filter((id) => id !== animationId);
        } else if (draft.profile.animations.some((animation) => animation.id === animationId)) {
          draft.exportSelection.push(animationId);
        }
      });
    },
    setExportSelection: (animationIds) => {
      set((draft) => {
        const known = new Set(draft.profile.animations.map((animation) => animation.id));
        draft.exportSelection = animationIds.filter((id) => known.has(id));
      });
    },
    toggleGenerateClip: (clipName) => {
      set((draft) => {
        if (draft.generateSelection.includes(clipName)) {
          draft.generateSelection = draft.generateSelection.filter((name) => name !== clipName);
        } else if (draft.asset.meta?.clips.some((clip) => clip.name === clipName) === true) {
          draft.generateSelection.push(clipName);
        }
      });
    },
    setGenerateSelection: (clipNames) => {
      set((draft) => {
        const known = new Set(draft.asset.meta?.clips.map((clip) => clip.name) ?? []);
        draft.generateSelection = clipNames.filter((name) => known.has(name));
      });
    },
    beginGeneration: (total) => {
      set((state) => {
        state.generation = {
          status: "running",
          completed: 0,
          total: Math.max(0, Math.floor(total)),
          currentAnimId: null,
        };
      });
    },
    reportGenerationProgress: (completed, currentAnimId) => {
      set((state) => {
        if (state.generation.status !== "running") return;
        state.generation.completed = Math.min(state.generation.total, Math.max(0, Math.floor(completed)));
        state.generation.currentAnimId = currentAnimId;
      });
    },
    endGeneration: () => {
      set((state) => {
        state.generation = { status: "idle", completed: 0, total: 0, currentAnimId: null };
      });
    },
    setContactShape: (animationId, contactId, shape) => {
      set((state) => {
        const target = state.profile.animations.find((entry) => entry.id === animationId);
        const contact = target?.contacts.find((entry) => entry.id === contactId);
        if (contact === undefined || target === undefined) return;
        contact.shape = [...shape];
        target.autoGenerated = false;
        state.persistence.dirty = true;
      });
    },
    addExternal: () => {
      set((state) => {
        if (state.profile.externals.length >= 8) return;
        let index = state.profile.externals.length + 1;
        let name = "preset" + index;
        while (state.profile.externals.some((entry) => entry.name === name)) {
          index += 1;
          name = "preset" + index;
        }
        state.profile.externals.push({
          id: createId("external"),
          name,
          impulse: [0, 0, 0],
          offset: [0, 0, 0],
          onset: 0,
          duration: 0,
          shape: createShape(),
        });
        state.persistence.dirty = true;
      });
    },
    setExternalShape: (externalId, shape) => {
      set((state) => {
        const target = state.profile.externals.find((entry) => entry.id === externalId);
        if (target === undefined) return;
        target.shape = [...shape];
        state.persistence.dirty = true;
      });
    },
    removeExternal: (externalId) => {
      set((state) => {
        state.profile.externals = state.profile.externals.filter((entry) => entry.id !== externalId);
        state.persistence.dirty = true;
      });
    },
    renameExternal: (externalId, name) => {
      const trimmed = name.trim();
      if (!isValidProfileName(trimmed)) return { ok: false, message: t("store-error-profile-name-invalid") };
      const state = get();
      if (state.profile.externals.some((entry) => entry.id !== externalId && entry.name === trimmed)) {
        return { ok: false, message: t("store-error-profile-name-exists") };
      }
      set((draft) => {
        const target = draft.profile.externals.find((entry) => entry.id === externalId);
        if (target !== undefined) target.name = trimmed;
        draft.persistence.dirty = true;
      });
      return { ok: true };
    },
    adoptSuggestion: (suggestion) => {
      const context: ParamContext = {};
      if (suggestion.animationId !== undefined) context.animationId = suggestion.animationId;
      if (suggestion.foot !== undefined) context.foot = suggestion.foot;
      if (suggestion.externalId !== undefined) context.externalId = suggestion.externalId;
      return get().updateProfileParam(suggestion.paramId, context, suggestion.value);
    },
    applySessionSnapshot: (snapshot) => {
      set((state) => {
        state.settings = cloneJson(snapshot.settings);
        state.tuning = cloneJson(snapshot.tuning);
        state.preview = cloneJson(snapshot.preview);
        state.playback = cloneJson(snapshot.playback);
        state.design = cloneJson(snapshot.design);
        state.profile = cloneJson(snapshot.profile);
        state.clipLoopOverrides = { ...(snapshot.clipLoopOverrides ?? {}) };
        // Older sessions may omit the loop mode; re-derive it from the manual override or the
        // demo clip catalog so an old one-shot row cannot trip the loop balance check.
        for (const animation of state.profile.animations) {
          const override = state.clipLoopOverrides[animation.animId];
          if (override !== undefined) {
            animation.loopMode = override;
            continue;
          }
          const demo = findDemoClip(animation.animId);
          if (demo !== null) {
            if (!demo.loop) animation.loopMode = "once";
            else if (animation.loopMode === undefined) animation.loopMode = "loop";
          }
        }
        if (state.clip.name !== null) {
          const override = state.clipLoopOverrides[state.clip.name];
          if (override !== undefined) {
            state.clip.loop = override === "loop";
            state.playback.loopMode = state.clip.loop ? "loop" : "once";
          }
        }
        state.activeAnimationId = state.profile.animations[0]?.id ?? null;
        state.exportSelection = state.profile.animations.map((entry) => entry.id);
        const loadedClips = new Set(state.asset.meta?.clips.map((clip) => clip.name) ?? []);
        state.generateSelection = state.generateSelection.filter((name) => loadedClips.has(name));
        for (const slot of Object.keys(snapshot.rig.mapping) as BoneSlot[]) {
          const boneName = snapshot.rig.mapping[slot];
          state.rig.mapping[slot] = {
            bone: boneName,
            confidence: boneName === null ? "low" : "high",
            source: boneName === null ? "unmapped" : "manual",
            reason: t("store-rig-reason-session-restore"),
            candidates: boneName === null ? [] : [boneName],
          };
        }
        for (const foot of ["left", "right"] as const) {
          const info = snapshot.rig.sole[foot];
          state.rig.sole[foot] = {
            method: info.method,
            offsetM: info.offsetM,
            pointCount: info.pointCount,
            referenceBone: state.rig.mapping[foot === "left" ? "leftFoot" : "rightFoot"].bone,
            bindLowestHeightM: null,
            note: info.note,
          };
        }
        state.rig.missingBones = (Object.keys(state.rig.mapping) as BoneSlot[]).filter(
          (slot) => state.rig.mapping[slot].bone === null,
        );
        state.persistence.savedFingerprint = snapshot.asset?.fingerprint ?? null;
        state.persistence.savedAt = snapshot.savedAt;
        state.persistence.restored = true;
        state.persistence.dirty = false;
        if (state.analysis.status === "ready") state.analysis.status = "expired";
      });
      const next = get();
      playbackController.configure({
        speed: next.playback.speed,
        direction: next.playback.direction,
        loopMode: next.playback.loopMode,
        rootMotionMode: next.settings.rootMotionMode,
        rootMotionScale: next.preview.rootMotionScale,
        pelvisOffsetM: next.preview.pelvisOffsetM,
      });
    },
    markDirty: () => { set((state) => { state.persistence.dirty = true; }); },
    markSaved: (fingerprint) => {
      set((state) => {
        state.persistence.savedFingerprint = fingerprint;
        state.persistence.savedAt = nowIso();
        state.persistence.dirty = false;
      });
    },
    setPersistenceError: (message) => { set((state) => { state.persistence.lastError = message; }); },
    restoreSavedSession: () => {
      purgeStaleArchives();
      const entries = listArchives();
      const activeId = readActiveArchiveId();
      const active = activeId === null ? null : readArchive(activeId);
      const newest = entries[0] === undefined ? null : readArchive(entries[0].id);
      const chosen = active ?? newest;
      if (chosen !== null) {
        get().applySessionSnapshot(chosen.document);
        set((state) => {
          state.archive = {
            id: chosen.id,
            name: chosen.name,
            assetFingerprint: chosen.document.asset?.fingerprint ?? null,
            entries: listArchives(),
          };
        });
        writeActiveArchiveId(chosen.id);
        get().log("info", "persistence", t("store-log-archive-restored", { name: chosen.name }));
        return;
      }
      const legacy = loadLastSession();
      if (legacy === null) {
        set((state) => { state.archive.entries = entries; });
        return;
      }
      get().applySessionSnapshot(legacy.snapshot);
      const id = createId("archive");
      const name = uniqueArchiveName(defaultArchiveName(legacy.snapshot.asset?.name ?? null), entries);
      const written = writeStoredArchive(id, name, buildSessionDocument(legacy.snapshot));
      if (!written.ok) {
        set((state) => {
          state.archive.entries = entries;
          state.persistence.lastError = written.message ?? t("store-error-migrate-session");
        });
        return;
      }
      writeActiveArchiveId(id);
      set((state) => {
        state.archive = {
          id,
          name,
          assetFingerprint: legacy.snapshot.asset?.fingerprint ?? null,
          entries: listArchives(),
        };
      });
      get().log("info", "persistence", t("store-log-session-migrated", { name }));
    },
    ensureArchiveForAsset: (fingerprint, assetName) => {
      const before = get().archive;
      if (before.id !== null && before.assetFingerprint === fingerprint) return;
      const defaultName = defaultArchiveName(assetName);
      const matches = before.entries.filter((entry) => entry.assetFingerprint === fingerprint);
      const matching = matches.find((entry) => entry.name === defaultName) ?? matches[0];
      if (matching !== undefined) {
        const opened = get().openArchive(matching.id);
        if (opened.ok) {
          const nameTaken = before.entries.some((entry) => entry.id !== matching.id && entry.name === defaultName);
          if (get().archive.name !== defaultName && !nameTaken) {
            get().renameArchive(matching.id, defaultName);
          }
          return;
        }
      }
      let changed = false;
      set((state) => {
        if (state.archive.id !== null && state.archive.assetFingerprint === fingerprint) return;
        if (state.archive.id !== null && state.archive.assetFingerprint !== null && state.archive.assetFingerprint !== fingerprint) {
          // A different asset keeps the previous archive and starts a new one. The old file stays
          // in the empty-state list, and the header shows the new file name before the first write.
          state.archive.id = null;
          state.archive.name = uniqueArchiveName(defaultArchiveName(assetName), state.archive.entries);
          state.archive.assetFingerprint = fingerprint;
          state.persistence.savedAt = null;
          state.persistence.dirty = true;
          changed = true;
          return;
        }
        if (state.archive.assetFingerprint !== fingerprint) {
          state.archive.assetFingerprint = fingerprint;
          if (state.archive.id === null && state.archive.name === archiveUntitledName()) {
            state.archive.name = uniqueArchiveName(defaultArchiveName(assetName), state.archive.entries);
          }
          state.persistence.dirty = true;
          changed = true;
        }
      });
      if (changed) get().log("info", "persistence", t("store-log-archive-for-asset", { name: get().archive.name }));
    },
    saveCurrentArchive: () => {
      const state = get();
      const snapshot = buildSnapshotFromState(state);
      const document = buildSessionDocument(snapshot);
      let name = state.archive.name;
      if (state.archive.id === null) {
        const base = name === archiveUntitledName() ? defaultArchiveName(snapshot.asset?.name ?? null) : name;
        name = uniqueArchiveName(normalizeArchiveName(base), state.archive.entries);
      }
      const id = state.archive.id ?? createId("archive");
      const written = writeStoredArchive(id, name, document);
      if (!written.ok) {
        const message = t("store-error-archive-write", { message: written.message ?? t("store-error-storage-unavailable") });
        get().setPersistenceError(written.message ?? t("store-error-storage-unavailable"));
        return { ok: false, message };
      }
      // Keep the legacy last/asset keys so an asset re-import keeps finding its parameters.
      saveLastSession(document);
      if (snapshot.asset !== null) saveAssetSession(snapshot.asset.fingerprint, document);
      writeActiveArchiveId(id);
      const fingerprint = snapshot.asset?.fingerprint ?? null;
      set((draft) => {
        draft.archive = { id, name, assetFingerprint: fingerprint, entries: listArchives() };
        draft.persistence.savedFingerprint = fingerprint;
        draft.persistence.savedAt = nowIso();
        draft.persistence.dirty = false;
        draft.persistence.lastError = null;
      });
      return { ok: true, message: t("store-message-archive-saved", { name }) };
    },
    saveArchiveAs: (name) => {
      if (name.trim().length === 0) return { ok: false, message: t("store-error-archive-name-empty") };
      const state = get();
      const unique = uniqueArchiveName(normalizeArchiveName(name), state.archive.entries);
      const snapshot = buildSnapshotFromState(state);
      const document = buildSessionDocument(snapshot);
      const id = createId("archive");
      const written = writeStoredArchive(id, unique, document);
      if (!written.ok) {
        return {
          ok: false,
          message: t("store-error-archive-write", { message: written.message ?? t("store-error-storage-unavailable") }),
        };
      }
      saveLastSession(document);
      if (snapshot.asset !== null) saveAssetSession(snapshot.asset.fingerprint, document);
      writeActiveArchiveId(id);
      const fingerprint = snapshot.asset?.fingerprint ?? null;
      set((draft) => {
        draft.archive = { id, name: unique, assetFingerprint: fingerprint, entries: listArchives() };
        draft.persistence.savedFingerprint = fingerprint;
        draft.persistence.savedAt = nowIso();
        draft.persistence.dirty = false;
        draft.persistence.lastError = null;
      });
      get().log("success", "persistence", t("store-log-archive-saved-as", { name: unique }));
      return { ok: true, message: t("store-message-archive-saved-as", { name: unique }) };
    },
    openArchive: (id) => {
      const record = readArchive(id);
      if (record === null) return { ok: false, message: t("store-error-archive-missing") };
      get().applySessionSnapshot(record.document);
      writeActiveArchiveId(id);
      set((state) => {
        state.archive = {
          id,
          name: record.name,
          assetFingerprint: record.document.asset?.fingerprint ?? null,
          entries: listArchives(),
        };
      });
      const currentFingerprint = get().asset.meta?.fingerprint ?? null;
      const savedFingerprint = record.document.asset?.fingerprint ?? null;
      const message = savedFingerprint !== null && currentFingerprint !== null && savedFingerprint !== currentFingerprint
        ? t("store-message-archive-opened-other", { name: record.name })
        : t("store-message-archive-opened", { name: record.name });
      get().log("info", "persistence", message);
      return { ok: true, message };
    },
    renameArchive: (id, name) => {
      if (name.trim().length === 0) return { ok: false, message: t("store-error-archive-name-empty") };
      const state = get();
      const unique = uniqueArchiveName(normalizeArchiveName(name), state.archive.entries, id);
      const renamed = renameStoredArchive(id, unique);
      if (!renamed.ok) return { ok: false, message: renamed.message ?? t("store-error-rename-failed") };
      set((draft) => {
        draft.archive.entries = listArchives();
        if (draft.archive.id === id) draft.archive.name = unique;
      });
      get().log("info", "persistence", t("store-log-archive-renamed", { name: unique }));
      return { ok: true, message: t("store-message-archive-renamed", { name: unique }) };
    },
    deleteArchive: (id) => {
      const record = readArchive(id);
      const removed = deleteStoredArchive(id);
      if (!removed.ok) return { ok: false, message: removed.message ?? t("store-error-delete-failed") };
      set((draft) => {
        draft.archive.entries = listArchives();
        if (draft.archive.id === id) {
          draft.archive.id = null;
          draft.archive.name = archiveUntitledName();
          draft.archive.assetFingerprint = draft.asset.meta?.fingerprint ?? null;
          draft.persistence.savedFingerprint = null;
          draft.persistence.savedAt = null;
          draft.persistence.dirty = false;
          draft.persistence.lastError = null;
        }
      });
      const message = record === null
        ? t("store-message-archive-deleted")
        : t("store-message-archive-deleted-named", { name: record.name });
      get().log("info", "persistence", message);
      return { ok: true, message };
    },
    exportArchiveFile: () => {
      const state = get();
      const snapshot = buildSnapshotFromState(state);
      const document = buildSessionDocument(snapshot);
      const fallback = defaultArchiveName(state.asset.meta?.name ?? null);
      const name = archiveFileName(state.archive.name === archiveUntitledName() ? fallback : state.archive.name);
      downloadTextFile(name, JSON.stringify(document, null, 2), "application/json;charset=utf-8");
      set((draft) => {
        draft.exportInfo.lastExportAt = nowIso();
        draft.exportInfo.lastExportName = name;
        draft.exportInfo.message = t("store-message-exported-archive");
      });
      get().log("success", "export", t("store-log-exported-archive", { name }));
    },
    exportProfileToml: () => {
      const state = get();
      const profile = profileForExport(state.profile, state.exportSelection);
      if (profile === null) {
        get().notice("warn", t("store-notice-select-animation"));
        return;
      }
      const report = evaluateLoadChecks({ profile, tuning: state.tuning, gravityMps2: state.settings.gravityMps2 });
      const name = profileFileName(state.archive.name);
      const document = buildProfileDocument(profile, report, __APP_VERSION__);
      downloadTextFile(name, document, "text/plain;charset=utf-8");
      set((draft) => {
        draft.exportInfo.lastExportAt = nowIso();
        draft.exportInfo.lastExportName = name;
        draft.exportInfo.message = report.passed
          ? t("store-message-exported-profile")
          : t("store-message-exported-profile-with-errors", { count: report.errors.length });
      });
      get().log(report.passed ? "success" : "warn", "export", t("store-log-exported-profile", { name }));
    },
    exportProfileToFileHandle: async (handle) => {
      const state = get();
      const profile = profileForExport(state.profile, state.exportSelection);
      if (profile === null) return { ok: false, message: t("store-error-select-animations") };
      const report = evaluateLoadChecks({ profile, tuning: state.tuning, gravityMps2: state.settings.gravityMps2 });
      const document = buildProfileDocument(profile, report, __APP_VERSION__);
      const writeError = await writeTextToFileHandle(handle, document);
      if (writeError !== null) return { ok: false, message: t("store-error-write-file", { error: writeError }) };
      set((draft) => {
        draft.exportInfo.lastExportAt = nowIso();
        draft.exportInfo.lastExportName = handle.name;
        draft.exportInfo.message = report.passed
          ? t("store-message-exported-profile")
          : t("store-message-exported-profile-with-errors", { count: report.errors.length });
      });
      get().log(report.passed ? "success" : "warn", "export", t("store-log-exported-profile", { name: handle.name }));
      return { ok: true };
    },
    copyProfileToml: async () => {
      const state = get();
      const profile = profileForExport(state.profile, state.exportSelection);
      if (profile === null) return { ok: false, message: t("store-error-select-animations") };
      const report = evaluateLoadChecks({ profile, tuning: state.tuning, gravityMps2: state.settings.gravityMps2 });
      const document = buildProfileDocument(profile, report, __APP_VERSION__);
      const ok = await copyTextToClipboard(document);
      if (ok) {
        get().notice("success", t("store-notice-profile-copied"));
        return { ok: true };
      }
      return { ok: false, message: t("store-error-clipboard") };
    },
    exportSessionJson: () => {
      const state = get();
      const snapshot = buildSnapshotFromState(state);
      const document = buildSessionDocument(snapshot);
      const name = archiveFileName(state.archive.id === null
        ? defaultArchiveName(state.asset.meta?.name ?? null)
        : state.archive.name);
      downloadTextFile(name, JSON.stringify(document, null, 2), "application/json;charset=utf-8");
      set((draft) => {
        draft.exportInfo.lastExportAt = nowIso();
        draft.exportInfo.lastExportName = name;
        draft.exportInfo.message = t("store-message-exported-session");
      });
      get().log("success", "export", t("store-log-exported-session", { name }));
    },
    copySessionJson: async () => {
      const state = get();
      const snapshot = buildSnapshotFromState(state);
      const document = buildSessionDocument(snapshot);
      const ok = await copyTextToClipboard(JSON.stringify(document, null, 2));
      if (ok) {
        get().notice("success", t("store-notice-session-copied"));
        return { ok: true };
      }
      return { ok: false, message: t("store-error-clipboard") };
    },
    importSessionFile: async (file) => {
      const text = await readTextFile(file);
      if (text === null) return { ok: false, message: t("store-error-read-file") };
      const result = parseSessionDocument(text);
      if (!result.ok || result.snapshot === undefined) {
        return { ok: false, message: result.errors.join(t("session-list-separator")) };
      }
      const snapshot = result.snapshot;
      get().applySessionSnapshot(snapshot);
      const entries = get().archive.entries;
      const name = uniqueArchiveName(normalizeArchiveName(file.name), entries);
      const id = createId("archive");
      const document = buildSessionDocument(snapshot);
      const written = writeStoredArchive(id, name, document);
      if (!written.ok) {
        set((state) => { state.persistence.lastError = written.message ?? t("store-error-storage-unavailable"); });
        return {
          ok: false,
          message: t("store-error-restored-not-saved", { message: written.message ?? t("store-error-storage-unavailable") }),
        };
      }
      writeActiveArchiveId(id);
      set((state) => {
        state.archive = {
          id,
          name,
          assetFingerprint: snapshot.asset?.fingerprint ?? null,
          entries: listArchives(),
        };
      });
      get().log("success", "persistence", t("store-log-imported-archive", { name, file: file.name }));
      return { ok: true, message: t("store-message-imported-archive", { name }) };
    },
    importProfileFile: async (file) => {
      const text = await readTextFile(file);
      if (text === null) return { ok: false, message: t("store-error-read-file") };
      const parsed = parseProfileToml(text);
      if (!parsed.ok || parsed.parsed === undefined) {
        return { ok: false, message: parsed.errors.join(t("session-list-separator")) };
      }
      const current = get().profile;
      const merged = mergeParsedProfile(parsed.parsed, current, (animId) => createAnimationForClip(animId));
      set((state) => {
        state.profile = cloneJson(merged);
        state.persistence.dirty = true;
      });
      get().log("success", "persistence", t("store-log-imported-profile", { file: file.name }));
      return { ok: true };
    },
    refreshLocale: () => {
      set((state) => {
        if (isUntitledArchiveName(state.archive.name)) state.archive.name = archiveUntitledName();
        if (state.asset.meta === null) {
          state.rig = {
            mapping: createDefaultRigMapping(),
            sole: createDefaultSoleReport(),
            soleBaseline: createDefaultSoleReport(),
            missingBones: ["root", "leftFoot", "rightFoot"],
          };
        }
      });
    },

    clearLocalData: () => {
      set((state) => {
        state.persistence = { savedFingerprint: null, savedAt: null, restored: false, dirty: false, lastError: null };
        state.exportInfo = { lastExportAt: null, lastExportName: null, message: null };
        state.archive = {
          id: null,
          name: archiveUntitledName(),
          assetFingerprint: state.asset.meta?.fingerprint ?? null,
          entries: [],
        };
      });
      writeActiveArchiveId(null);
      get().log("info", "persistence", t("store-log-cleared-local"));
    },
    setExportMessage: (message) => { set((state) => { state.exportInfo.message = message; }); },
  })),
);

function buildSnapshotFromState(state: StudioState): SessionSnapshot {
  const metrics: Record<string, number | null> = {};
  const result = state.analysis.result;
  if (result !== null) {
    for (const readout of result.readouts) metrics[readout.id] = readout.value;
  }
  const mapping = {} as SessionSnapshot["rig"]["mapping"];
  for (const slot of Object.keys(state.rig.mapping) as BoneSlot[]) {
    mapping[slot] = state.rig.mapping[slot].bone;
  }
  return {
    appVersion: __APP_VERSION__,
    savedAt: nowIso(),
    asset: state.asset.meta === null ? null : {
      name: state.asset.meta.name,
      format: state.asset.meta.format,
      fingerprint: state.asset.meta.fingerprint,
      fileSize: state.asset.meta.fileSize,
      upAxis: state.asset.meta.sourceUpAxis,
      unitScale: state.asset.meta.appliedUnitScale,
      boneCount: state.asset.meta.boneCount,
      clipCount: state.asset.meta.clips.length,
    },
    clip: state.clip.name === null ? null : {
      name: state.clip.name,
      duration: state.clip.duration,
      role: state.clip.role,
    },
    rig: {
      mapping,
      sole: {
        left: { method: state.rig.sole.left.method, offsetM: state.rig.sole.left.offsetM, pointCount: state.rig.sole.left.pointCount, note: state.rig.sole.left.note },
        right: { method: state.rig.sole.right.method, offsetM: state.rig.sole.right.offsetM, pointCount: state.rig.sole.right.pointCount, note: state.rig.sole.right.note },
      },
    },
    settings: cloneJson(state.settings),
    tuning: cloneJson(state.tuning),
    preview: cloneJson(state.preview),
    playback: cloneJson(state.playback),
    design: cloneJson(state.design),
    profile: cloneJson(state.profile),
    clipLoopOverrides: { ...state.clipLoopOverrides },
    analysisSummary: result === null ? null : {
      algorithmVersion: result.algorithmVersion,
      settingsHash: result.settingsHash,
      confidence: result.confidence.level,
      warnings: result.warnings.map((warning) => warning.code + ": " + warning.message),
      metrics,
    },
    units: { length: "m", time: "s", mass: "kg", force: "N", impulse: "N*s" },
  };
}

/** Current snapshot, used by the effects layer for autosave. */
export function buildCurrentSnapshot(): SessionSnapshot {
  return buildSnapshotFromState(useStudioStore.getState());
}

/** Convenience: read a numeric analysis setting through the specs table. */
export function getAnalysisSettingValue(id: string): number | null {
  return readAnalysisSetting(useStudioStore.getState().settings, id);
}

/** Convenience: read a numeric tuning value through the specs table. */
export function getTuningValue(id: string): number | null {
  return readTuningSetting(useStudioStore.getState().tuning, id);
}
