import { expect, test } from "./fixtures";
import { collectConsoleErrors, loadDemoAndAnalyze } from "./helpers";

test("renders slip, impulse and body-velocity labels on the preview", async ({ page }) => {
  const errors = collectConsoleErrors(page);
  await loadDemoAndAnalyze(page);
  await page.evaluate(() => {
    const hook = (window as unknown as {
      __studio: {
        getState: () => {
          setGenerateSelection: (names: string[]) => void;
          toggleDebugPreview: (key: string) => void;
          updatePreview: (patch: { showBones?: boolean }) => void;
        };
        getPlaybackState: () => { seek: (time: number) => void; pause: () => void };
      };
    }).__studio;
    hook.getState().setGenerateSelection(["Walk_Fwd_Loop"]);
  });
  await page.getByRole("button", { name: "自动计算动画参数" }).click();
  await expect.poll(async () => {
    return page.evaluate(() => {
      const hook = (window as unknown as {
        __studio: {
          getState: () => {
            profile: { animations: Array<{ animId: string; contacts: Array<{ impulse: [number, number, number] }> }> };
          };
        };
      }).__studio;
      const animation = hook.getState().profile.animations.find((entry) => entry.animId === "Walk_Fwd_Loop");
      return animation?.contacts[0]?.impulse[0] ?? 0;
    });
  }, { timeout: 120_000 }).toBeGreaterThan(0);
  await page.evaluate(() => {
    const hook = (window as unknown as {
      __studio: {
        getState: () => {
          analysis: { result: { contacts: Array<{ foot: string; startTime: number; endTime: number }> } | null };
          toggleDebugPreview: (key: string) => void;
          updatePreview: (patch: { showBones?: boolean }) => void;
        };
        getPlaybackState: () => { seek: (time: number) => void; pause: () => void };
      };
    }).__studio;
    const state = hook.getState();
    const contact = state.analysis.result?.contacts.find((entry) => entry.foot === "left");
    for (const key of ["slipTrajectory", "bodyVelocity", "footTrajectory", "driveImpulse", "originalAnimation"]) {
      state.toggleDebugPreview(key);
    }
    state.updatePreview({ showBones: true });
    hook.getPlaybackState().pause();
    hook.getPlaybackState().seek(contact === undefined ? 0.5 : (contact.startTime + contact.endTime) / 2);
  });
  await expect.poll(async () => page.locator(".viewport-debug-label").count(), { timeout: 20_000 }).toBeGreaterThan(0);
  const labels = await page.locator(".viewport-debug-label").allTextContents();
  expect(labels.some((text) => text.includes("滑移"))).toBe(true);
  expect(labels.some((text) => text.includes("N·s"))).toBe(true);
  expect(labels.some((text) => text.includes("m/s"))).toBe(true);
  await page.screenshot({ path: "test-results/debug-previews.png", fullPage: false });
  expect(errors).toEqual([]);
});