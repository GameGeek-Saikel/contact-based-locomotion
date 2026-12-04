import type { AnalyzeClip } from "./api";
import { analyzeClip as analyze } from "./analyze";

/**
 * Sample the bound clip on a private clone and derive every metric.
 * The analyzer never mutates the live scene, never disposes shared resources, and never reads
 * the store; the runner owns scheduling and cancellation.
 */
export const analyzeClip: AnalyzeClip = analyze;
