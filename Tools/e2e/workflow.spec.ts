import { expect, test } from "./fixtures";
import { collectConsoleErrors, loadDemoAndAnalyze, readPlayback, readStudio } from "./helpers";

test.describe("animation workflow", () => {
  test("switches clips and drives transport controls", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);
    const first = await readStudio(page);
    expect(first.clip.name).not.toBeNull();

    // A / D cycles clips; the switch resets the time and re-runs the analysis.
    await page.keyboard.press("d");
    await expect
      .poll(async () => (await readStudio(page)).clip.name, { timeout: 20_000 })
      .not.toBe(first.clip.name);
    await expect.poll(async () => (await readPlayback(page)).time, { timeout: 10_000 }).toBe(0);
    await expect.poll(async () => (await readStudio(page)).analysis.status, { timeout: 60_000 }).toBe("ready");

    // Space toggles playback; arrows step exactly one frame at 30 fps.
    await page.keyboard.press("Space");
    await expect.poll(async () => (await readPlayback(page)).playing, { timeout: 5_000 }).toBe(true);
    await page.waitForTimeout(200);
    await page.keyboard.press("Space");
    await expect.poll(async () => (await readPlayback(page)).playing, { timeout: 5_000 }).toBe(false);
    const paused = await readPlayback(page);

    await page.keyboard.press("Home");
    await expect.poll(async () => (await readPlayback(page)).time, { timeout: 5_000 }).toBe(0);
    await page.keyboard.press("ArrowRight");
    await expect
      .poll(async () => (await readPlayback(page)).time, { timeout: 5_000 })
      .toBeCloseTo(1 / 30, 2);
    await page.keyboard.press("End");
    const ended = await readPlayback(page);
    expect(ended.time).toBeCloseTo(ended.duration, 2);
    expect(ended.duration).toBeGreaterThan(paused.duration - 0.01);
    expect(errors).toEqual([]);
  });

  test("seeks with the timeline without viewport overlay chrome", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    const timeline = page.getByRole("slider", { name: "时间轴定位" });
    const box = await timeline.boundingBox();
    if (box === null) throw new Error("timeline has no box");
    await page.mouse.click(box.x + box.width * 0.5, box.y + box.height * 0.5);
    const playback = await readPlayback(page);
    expect(playback.time).toBeGreaterThan(playback.duration * 0.3);
    expect(playback.playing).toBe(false);

    // The old overlay toolbar, legend, preview controls, and HUD stay removed. The only
    // viewport debug chrome is the bottom-right preview dock.
    await expect(page.getByRole("toolbar", { name: "预览叠加层开关" })).toHaveCount(0);
    await expect(page.getByLabel("叠加层图例")).toHaveCount(0);
    await expect(page.getByLabel("预览控制")).toHaveCount(0);
    await expect(page.locator(".viewport-hud")).toHaveCount(0);
    const debugBar = page.locator(".viewport-debug > .viewport-debug__toggle");
    await expect(debugBar).toBeVisible();
    await debugBar.click();
    await expect(page.locator(".viewport-debug__options [role=\"checkbox\"]")).toHaveCount(7);
    await debugBar.click();
  });

  test("keeps timeline drags from selecting text", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await expect(page.locator(".timeline")).toHaveCSS("user-select", "none");
    await expect(page.getByLabel("搜索动画")).toHaveCSS("user-select", "text");
    const label = page.locator(".timeline__label").first();
    const box = await label.boundingBox();
    if (box === null) throw new Error("timeline label has no box");
    await page.mouse.move(box.x + 8, box.y + box.height / 2);
    await page.mouse.down();
    await page.mouse.move(box.x + 140, box.y + box.height / 2, { steps: 8 });
    await page.mouse.up();
    expect(await page.evaluate(() => window.getSelection()?.toString() ?? "")).toBe("");
  });
});