import type { Page } from "@playwright/test";
import { expect, test } from "./fixtures";
import { loadDemoAndAnalyze, readStudio } from "./helpers";

/** Read the holder's world position from the dev inspection hook. */
async function readPreviewMotion(page: Page): Promise<{ holder: [number, number, number]; absoluteTime: number }> {
  return page.evaluate(() => {
    const hook = (window as unknown as {
      __studio: { getPreviewMotion: () => { holder: [number, number, number]; absoluteTime: number } };
    }).__studio;
    return hook.getPreviewMotion();
  });
}

test("cbl preview responds to an authored impulse change", async ({ page }) => {
  await loadDemoAndAnalyze(page);
  await page.evaluate(() => {
    const hook = (window as unknown as {
      __studio: {
        getState: () => {
          setGenerateSelection: (names: string[]) => void;
          toggleDebugPreview: (key: string) => void;
        };
      };
    }).__studio;
    hook.getState().setGenerateSelection(["Walk_Fwd_Loop"]);
    hook.getState().toggleDebugPreview("originalAnimation");
    hook.getState().toggleDebugPreview("footTrajectory");
    hook.getState().toggleDebugPreview("driveImpulse");
  });
  await page.getByRole("button", { name: "自动计算动画参数" }).click();
  await expect.poll(async () => (await readStudio(page)).profile.animations.find((a) => a.animId === "Walk_Fwd_Loop")?.contacts[0]?.impulse[0] ?? 0, { timeout: 120_000 }).toBeGreaterThan(50);
  await page.evaluate(() => {
    const hook = (window as unknown as {
      __studio: { getPlaybackState: () => { seek: (time: number) => void; pause: () => void } };
    }).__studio;
    hook.getPlaybackState().pause();
    hook.getPlaybackState().seek(0.5);
  });
  await page.waitForTimeout(500);
  const before = await readPreviewMotion(page);
  await page.evaluate(() => {
    const hook = (window as unknown as {
      __studio: {
        getState: () => {
          profile: {
            animations: Array<{
              id: string;
              animId: string;
              contacts: Array<{ id: string; part: string }>;
            }>;
          };
          updateProfileParam: (
            specId: string,
            context: { animationId?: string; contactId?: string; foot?: string },
            value: number,
          ) => unknown;
        };
      };
    }).__studio;
    const state = hook.getState();
    const animation = state.profile.animations.find((entry) => entry.animId === "Walk_Fwd_Loop");
    for (const contact of animation?.contacts ?? []) {
      state.updateProfileParam(
        "contact.impulseForward",
        { animationId: animation?.id, contactId: contact.id, foot: contact.part },
        1000,
      );
    }
  });
  await expect.poll(async () => (await readStudio(page)).profile.animations.find((a) => a.animId === "Walk_Fwd_Loop")?.contacts[0]?.impulse[0] ?? 0, { timeout: 20_000 }).toBe(1000);
  await expect.poll(async () => Math.abs((await readPreviewMotion(page)).holder[0] - before.holder[0]) > 0.05, { timeout: 20_000 }).toBe(true);
  const motion = await readPreviewMotion(page);
  // The walk starts near rest; half a second of the replay already carries the body about 0.5 m,
  // and a changed impulse must move the replay rather than the measured reference.
  expect(motion.holder[0]).toBeGreaterThan(0.4);
  await page.screenshot({ path: "test-results/cbl-preview-wrong-impulse.png", fullPage: false });
});
