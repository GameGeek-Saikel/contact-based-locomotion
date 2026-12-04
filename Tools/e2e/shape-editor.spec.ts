import { expect, test } from "./fixtures";
import { loadDemoAndAnalyze } from "./helpers";

test("shape editor opens like the impulse row and hints on its label", async ({ page }) => {
  await loadDemoAndAnalyze(page);
  await page.evaluate(() => {
    const hook = (window as unknown as { __studio: { getState: () => { setGenerateSelection: (names: string[]) => void } } }).__studio;
    hook.getState().setGenerateSelection(["Walk_Fwd_Loop"]);
  });
  await page.getByRole("button", { name: "自动计算动画参数" }).click();
  await page.waitForFunction(() => {
    const hook = (window as unknown as { __studio: { getState: () => { profile: { animations: Array<{ animId: string; contacts: Array<{ shape: number[] }> }> } } } }).__studio;
    const animation = hook.getState().profile.animations.find((entry) => entry.animId === "Walk_Fwd_Loop");
    return (animation?.contacts[0]?.shape.length ?? 0) > 4;
  }, undefined, { timeout: 120_000 });

  const shape = page.locator(".pp-shape-control").first();
  const toggle = shape.locator(".pp-shape-toggle");
  await expect(toggle).toHaveAttribute("aria-expanded", "false");
  await expect(shape.locator(".pp-shape-sample-row")).toHaveCount(0);

  await toggle.click();
  await expect(toggle).toHaveAttribute("aria-expanded", "true");
  await expect(shape.locator(".pp-shape-sample-row").first()).toBeVisible();
  expect(await shape.locator(".pp-shape-sample-row").count()).toBeGreaterThan(4);

  await shape.locator(".pp-shape-field .ctl-field-label").hover();
  await expect(page.getByRole("tooltip")).toContainText("带符号累积交付");
});
