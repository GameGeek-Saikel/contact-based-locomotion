/**
 * CLIFF resources in load order. Raw imports keep the worker bundle free of the tooling virtual
 * module while `@cliff-format/vite` still validates every file and generates the entry-ID types.
 */
import enAnalysis from "../locales/en-US/analysis.cliff?raw";
import enApp from "../locales/en-US/app.cliff?raw";
import enCore from "../locales/en-US/core.cliff?raw";
import enDebug from "../locales/en-US/debug.cliff?raw";
import enParameters from "../locales/en-US/parameters.cliff?raw";
import enShell from "../locales/en-US/shell.cliff?raw";
import enTimeline from "../locales/en-US/timeline.cliff?raw";
import zhAnalysis from "../locales/zh-CN/analysis.cliff?raw";
import zhApp from "../locales/zh-CN/app.cliff?raw";
import zhCore from "../locales/zh-CN/core.cliff?raw";
import zhDebug from "../locales/zh-CN/debug.cliff?raw";
import zhParameters from "../locales/zh-CN/parameters.cliff?raw";
import zhShell from "../locales/zh-CN/shell.cliff?raw";
import zhTimeline from "../locales/zh-CN/timeline.cliff?raw";

export const resources: readonly string[] = [
  enAnalysis,
  enApp,
  enCore,
  enDebug,
  enParameters,
  enShell,
  enTimeline,
  zhAnalysis,
  zhApp,
  zhCore,
  zhDebug,
  zhParameters,
  zhShell,
  zhTimeline,
];
