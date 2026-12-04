import { writeFileSync } from "node:fs";
import { expect, test } from "./fixtures";
import {
  loadDemoAndAnalyze,
  numberInputByLabel,
  numberInputBySlider,
  openLeftTab,
  openRightTab,
  readPlayback,
  readStudio,
} from "./helpers";

test.describe("import robustness", () => {
  test("keeps the current asset when a broken file fails to import", async ({ page }) => {
    page.on("dialog", (dialog) => void dialog.accept());
    await loadDemoAndAnalyze(page);
    const before = await readStudio(page);
    const broken = test.info().outputPath("broken.glb");
    writeFileSync(broken, "this is not a glb file");
    await page.locator('input[type=file]').first().setInputFiles(broken);
    await expect(page.getByRole("alert").filter({ hasText: /导入失败/ })).toBeVisible({ timeout: 30_000 });
    const after = await readStudio(page);
    expect(after.asset.meta?.name).toBe(before.asset.meta?.name);
    expect(after.analysis.result?.contacts.length ?? 0).toBe(before.analysis.result?.contacts.length ?? 0);
  });

});

test.describe("analysis and mapping reactivity", () => {
  test("re-runs the analysis when a sampling setting changes", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    const before = await readStudio(page);
    expect(before.analysis.result?.metrics.sampleCount ?? 0).toBeGreaterThan(100);

    await openLeftTab(page, /^设置/);
    const rateInput = numberInputBySlider(page, "分析采样率 滑块");
    await rateInput.fill("60");
    await rateInput.press("Enter");
    await expect.poll(async () => (await readStudio(page)).settings.sampleRateHz, { timeout: 10_000 }).toBe(60);
    await expect.poll(async () => (await readStudio(page)).analysis.status, { timeout: 90_000 }).toBe("ready");
    const after = await readStudio(page);
    expect(after.analysis.result?.metrics.sampleCount ?? 0).toBeLessThan(before.analysis.result?.metrics.sampleCount ?? 0);
  });

  test("scrubs a settings value by dragging its input", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await openLeftTab(page, /^设置/);
    const input = numberInputByLabel(page, "重力加速度");
    await input.scrollIntoViewIfNeeded();
    const before = (await readStudio(page)).settings.gravityMps2;
    const box = await input.boundingBox();
    if (box === null) throw new Error("gravity input has no box");
    await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
    await page.mouse.down();
    await page.mouse.move(box.x + box.width / 2 + 40, box.y + box.height / 2, { steps: 10 });
    await page.mouse.up();
    await expect.poll(async () => (await readStudio(page)).settings.gravityMps2).toBeCloseTo(before + 0.1, 2);
  });

  test("applies a live unit and axis change to the model", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await openLeftTab(page, /^设置/);

    await page.getByLabel("上轴", { exact: true }).selectOption("1");
    await expect.poll(async () => (await readStudio(page)).asset.meta?.sourceUpAxis).toBe("Z");
    await expect.poll(async () => (await readStudio(page)).analysis.status, { timeout: 90_000 }).toBe("ready");

    const scale = numberInputByLabel(page, "单位缩放");
    await scale.fill("2");
    await scale.press("Enter");
    await expect.poll(async () => (await readStudio(page)).asset.meta?.appliedUnitScale).toBe(2);
    await expect.poll(async () => (await readStudio(page)).analysis.status, { timeout: 90_000 }).toBe("ready");
  });

  test("re-runs the analysis when a bone mapping changes", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await openLeftTab(page, /^设置/);
    const rootSelect = page.getByLabel("根骨骼", { exact: true });
    const options = await rootSelect.locator("option").evaluateAll((nodes) => nodes.map((node) => (node as HTMLOptionElement).value));
    const alternative = options.find((value) => value.length > 0 && value !== "root");
    if (alternative === undefined) throw new Error("no alternative root bone");
    await rootSelect.selectOption(alternative);
    await expect.poll(async () => (await readStudio(page)).rig.mapping.root?.bone).toBe(alternative);
    await expect.poll(async () => (await readStudio(page)).analysis.status, { timeout: 90_000 }).toBe("ready");
  });
});

test.describe("profile guidance and keyboard safety", () => {
  test("switching clips does not create or change contact rows", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    const first = await readStudio(page);
    expect(first.profile.animations.map((entry) => entry.animId)).toEqual(["Walk_Fwd_Loop"]);
    const walk = first.profile.animations[0];
    expect(walk?.binding.strideM).toBeCloseTo(1.4, 2);
    expect(walk?.binding.cadenceMaxHz).toBeCloseTo(1.35, 2);
    expect(walk?.binding.stanceWindowS).toBeCloseTo(0.62, 2);

    await page.locator(".timeline__rail-search-input").fill("Walk_L_Loop");
    await page.locator(".timeline__rail-item").first().click();
    await expect.poll(async () => (await readStudio(page)).clip.name, { timeout: 30_000 }).toBe("Walk_L_Loop");
    await expect.poll(async () => (await readStudio(page)).analysis.status, { timeout: 90_000 }).toBe("ready");
    const second = await readStudio(page);
    expect(second.profile.animations.map((entry) => entry.animId)).toEqual(["Walk_Fwd_Loop"]);
    expect(second.activeAnimationId).toBeNull();
    await expect(page.getByText("当前动画还没有接触行").first()).toBeVisible();

    await openRightTab(page, /^导出$/);
    await expect(page.locator(".pp-export-row")).toHaveCount(1);
    await expect(page.locator(".pp-export-row input:checked")).toHaveCount(1);
    await expect(page.getByText("移动状态阶梯")).toHaveCount(0);
    await expect(page.getByRole("button", { name: "添加状态" })).toHaveCount(0);
  });

  test("rejects a broken session file and does not steal Space from focused inputs", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await openRightTab(page, /^导出$/);
    const broken = test.info().outputPath("broken-session.json");
    writeFileSync(broken, JSON.stringify({ schema: "locomotion-studio/9.9" }));
    await page.getByLabel("选择工作台会话").setInputFiles(broken);
    await expect(page.getByText(/版本不受支持|导入失败/).first()).toBeVisible();

    await openRightTab(page, /^参数$/);
    const massInput = numberInputByLabel(page, "质量");
    await massInput.click();
    const playingBefore = (await readPlayback(page)).playing;
    await page.keyboard.press("Space");
    await page.waitForTimeout(150);
    expect((await readPlayback(page)).playing).toBe(playingBefore);
  });
});