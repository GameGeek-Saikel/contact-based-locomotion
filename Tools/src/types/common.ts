/**
 * Shared primitive types for the studio.
 *
 * All numeric values in the store are SI: meters, seconds, kilograms, newtons.
 * Degrees appear only in fields whose name ends in `Deg`, and only for display.
 */

/** Foot side. */
export type Foot = "left" | "right";

/** Feet, in a stable order for tables and iteration. */
export const FEET: readonly Foot[] = ["left", "right"];

/** Confidence of a derived or matched value. */
export type Confidence = "high" | "medium" | "low";

/** Three-component vector, UI copy only. Hot paths use Float32Array. */
export type Vec3 = [number, number, number];

/** Animation purpose label. It decides which profile state receives suggestions. */
export type ClipRole = "idle" | "walk" | "jog" | "run" | "jump" | "custom";

/** Root motion handling. */
export type RootMotionMode = "auto" | "root-motion" | "in-place";

/** How the clip behaves at its ends. */
export type LoopMode = "once" | "loop" | "pingpong";

/** Log severity. */
export type LogLevel = "info" | "warn" | "error" | "success";

/** Log category shown in the debug panel. */
export type LogCategory = "asset" | "analysis" | "settings" | "export" | "persistence" | "app";

/** Notification severity. */
export type NoticeLevel = "info" | "warn" | "error" | "success";
