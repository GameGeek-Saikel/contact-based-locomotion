import { expect, type Page } from "@playwright/test";

/** Shape of the dev-only inspection hook exposed by main.tsx. */
interface StudioState {
  asset: {
    status: string;
    meta: {
      name: string;
      format: string;
      clips: Array<{ name: string; duration: number }>;
      boneCount: number;
      appliedUnitScale: number;
      sourceUpAxis: string;
    } | null;
    error: { message: string } | null;
    associations: Array<{ id: string; name: string; source: string; clipNames: string[]; fileSize: number }>;
  };
  clip: { name: string | null; duration: number; role: string; loop: boolean };
  clipLoopOverrides: Record<string, "loop" | "once">;
  playback: { loopMode: string };
  analysis: {
    status: string;
    progress: { ratio: number } | null;
    result: {
      clipName: string;
      metrics: {
        sampleCount: number;
        contact: { groundedRatio: number };
        gait: { strideLengthM: number | null };
      };
      confidence: { level: string };
      contacts: Array<{
        startTime: number;
        endTime: number;
        foot: "left" | "right";
        loopWrapGroup?: string;
        loopWrapContinuation?: boolean;
      }>;
      loop: { mode: "loop" | "once"; autoMode: "loop" | "once"; source: "auto" | "manual" };
      timings: { usedWorker: boolean; totalMs: number };
    } | null;
    error: string | null;
  };
  settings: { rootMotionMode: string; sampleRateHz: number; gravityMps2: number };
  preview: {
    showWorldAxes: boolean;
    showModelAxes: boolean;
    gridCellSizeM: number;
    showGroundGrid: boolean;
    orthographicView: boolean;
    unlitRendering: boolean;
    showBones: boolean;
  };
  activeAnimationId: string | null;
  exportSelection: string[];
  archive: {
    id: string | null;
    name: string;
    assetFingerprint: string | null;
    entries: Array<{
      id: string;
      name: string;
      updatedAt: string;
      assetName: string | null;
      assetFingerprint: string | null;
    }>;
  };
  profile: {
    character: { mass: number; turnAccel: number; pivotRate: number };
    animations: Array<{
      id: string;
      animId: string;
      role: string;
      contacts: Array<{
        id: string;
        part: "left" | "right";
        contactIndex: number;
        onset: number;
        impulse: [number, number, number];
        curve: { kind: string; peak: number; hold: number; decay: number; brake: number; split: number };
      }>;
      binding: {
        patternRegime: string;
        strideM: number;
        cadenceMaxHz: number;
        stanceWindowS: number;
        solePointCount: number;
        contactIndices: Record<"left" | "right", number[]>;
      };
    }>;
  };
  persistence: { dirty: boolean };
  logs: Array<{ level: string; message: string }>;
  rig: { mapping: Record<string, { bone: string | null }> };
}

interface StudioHook {
  getState: () => StudioState;
  getPlaybackState: () => { time: number; playing: boolean; duration: number; clipName: string | null };
}

/** Read the studio store through the dev hook. */
export async function readStudio(page: Page): Promise<StudioState> {
  return page.evaluate(() => {
    const hook = (window as unknown as { __studio?: StudioHook }).__studio;
    if (hook === undefined) throw new Error("studio hook is missing; is this a dev build?");
    return hook.getState();
  });
}

/** Read the playback store through the dev hook. */
export async function readPlayback(
  page: Page,
): Promise<{ time: number; playing: boolean; duration: number; clipName: string | null }> {
  return page.evaluate(() => {
    const hook = (window as unknown as { __studio?: StudioHook }).__studio;
    if (hook === undefined) throw new Error("studio hook is missing; is this a dev build?");
    return hook.getPlaybackState();
  });
}

/** Open the studio, load the demo bundle from the start dialog, then wait for its analysis. */
export async function loadDemoAndAnalyze(page: Page, navigate = true): Promise<void> {
  if (navigate) await page.goto("/");
  const dialog = page.getByRole("dialog", { name: "开始" });
  await expect(dialog).toBeVisible({ timeout: 30_000 });
  await dialog.getByRole("button", { name: "载入 Demo 资产" }).click();
  await expect.poll(async () => (await readStudio(page)).asset.status, { timeout: 180_000 }).toBe("ready");
  await expect.poll(async () => (await readStudio(page)).analysis.status, { timeout: 180_000 }).toBe("ready");
}

/** Fail the test when the page logs a console error or throws. */
export function collectConsoleErrors(page: Page): string[] {
  const errors: string[] = [];
  page.on("console", (message) => {
    if (message.type() === "error") errors.push(message.text());
  });
  page.on("pageerror", (error) => errors.push(error.message));
  return errors;
}

/** Locate the number input of a parameter row by its slider label. */
export function numberInputBySlider(page: Page, sliderLabel: string) {
  return page
    .locator(".ctl-field-input-row")
    .filter({ has: page.getByLabel(sliderLabel) })
    .locator("input.ctl-field-input")
    .first();
}

/** Locate a labeled number input in the flat inspector. */
export function numberInputByLabel(page: Page, label: string) {
  return page.getByLabel(label, { exact: true }).first();
}

/** Locate a number input inside one contact segment by its visible label. */
export function stateContactInput(
  page: Page,
  label: string,
  animId = "Walk_Fwd_Loop",
  contactIndex = 0,
  part: "left" | "right" = "left",
) {
  const foot = part === "left" ? "左脚" : "右脚";
  const group = page.locator('section[aria-label="' + animId + " " + foot + " 接触 " + contactIndex + '"]').first();
  return group.getByLabel(label, { exact: true }).first();
}

/** Switch a left debug panel tab by its accessible name. */
export async function openLeftTab(page: Page, name: RegExp): Promise<void> {
  await page.getByRole("tab", { name }).first().click();
}

/** Switch a right panel tab by its label. */
export async function openRightTab(page: Page, name: RegExp): Promise<void> {
  await page.locator("button").filter({ hasText: name }).first().click();
}
