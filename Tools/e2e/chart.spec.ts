import { expect, test } from "./fixtures";
import { loadDemoAndAnalyze } from "./helpers";

test("draws the CBL body speed and acceleration for an in-place clip", async ({ page }) => {
  await loadDemoAndAnalyze(page);
  await page.evaluate(() => {
    const hook = (window as unknown as {
      __studio: {
        getState: () => {
          setGenerateSelection: (names: string[]) => void;
        };
      };
    }).__studio;
    hook.getState().setGenerateSelection(["Walk_Fwd_Loop"]);
  });
  await page.getByRole("button", { name: "自动计算动画参数" }).click();
  await expect.poll(async () => page.evaluate(() => {
    const hook = (window as unknown as {
      __studio: {
        getState: () => {
          profile: { animations: Array<{ animId: string; contacts: Array<{ impulse: [number, number, number] }> }> };
        };
      };
    }).__studio;
    const animation = hook.getState().profile.animations.find((entry) => entry.animId === "Walk_Fwd_Loop");
    return animation?.contacts[0]?.impulse[0] ?? 0;
  }), { timeout: 120_000 }).toBeGreaterThan(0);
  await page.locator(".viewport-chart__toggle").click();
  const canvas = page.locator(".dbg-chart-canvas");
  await expect(canvas).toHaveAttribute("aria-label", /根速度/);
  await page.locator(".viewport-chart__step").last().click();
  await expect(canvas).toHaveAttribute("aria-label", /根加速度/);
});