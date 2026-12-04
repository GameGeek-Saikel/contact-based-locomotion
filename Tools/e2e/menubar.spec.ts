import { fileURLToPath } from "node:url";
import { expect, test } from "./fixtures";
import { collectConsoleErrors, loadDemoAndAnalyze, openRightTab, readStudio, stateContactInput } from "./helpers";

/** UAL2 on disk, used to exercise generic animation association after removal. */
const UAL2_PATH = fileURLToPath(new URL("../../Demo/Assets/UniversalAnimationLibrary2/UAL2.glb", import.meta.url));

test.describe("menu bar commands", () => {
  test("toggles windows and resets the layout", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);

    await page.getByRole("menuitem", { name: "窗口" }).click();
    const timelineToggle = page.getByRole("menuitemcheckbox", { name: "时间轴" });
    await expect(timelineToggle).toHaveAttribute("aria-checked", "true");
    await timelineToggle.click();
    await expect(page.locator(".timeline-dock")).toHaveCount(0);

    await page.getByRole("menuitem", { name: "窗口" }).click();
    await page.getByRole("menuitemcheckbox", { name: "调试与数据面板" }).click();
    await expect(page.getByRole("complementary", { name: "调试与数据面板" })).toHaveCount(1);
    await expect(page.getByRole("button", { name: "展开调试面板" })).toBeVisible();

    await page.getByRole("menuitem", { name: "窗口" }).click();
    await page.getByRole("menuitem", { name: "重置窗口布局" }).click();
    await expect(page.locator(".timeline-dock")).toHaveCount(1);
    await expect(page.getByRole("complementary", { name: "调试与数据面板" })).toBeVisible();
    await expect(page.getByRole("tab", { name: /分析/ }).first()).toBeVisible();
    expect(errors).toEqual([]);
  });

  test("opens help sections and closes with Escape", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await page.getByRole("menuitem", { name: "帮助" }).click();
    await page.getByRole("menuitem", { name: "快捷键…" }).click();
    const help = page.getByRole("dialog", { name: "帮助" });
    await expect(help).toBeVisible();
    await expect(help.getByRole("tab", { name: "快捷键" })).toHaveAttribute("aria-selected", "true");
    await expect(help.getByText("Ctrl + S")).toBeVisible();

    await help.getByRole("tab", { name: "帮助文档" }).click();
    await expect(help.getByText("1. 准备资产")).toBeVisible();

    await page.keyboard.press("Escape");
    await expect(help).toHaveCount(0);
  });

  test("removes associated animation packs", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);
    const before = await readStudio(page);
    expect(before.asset.associations).toHaveLength(2);
    const clipCount = before.asset.meta?.clips.length ?? 0;

    await page.getByRole("menuitem", { name: "资产" }).click();
    await page.getByRole("menuitem", { name: /UAL2\.glb/ }).click();
    await expect.poll(async () => (await readStudio(page)).asset.associations.length).toBe(1);
    const after = await readStudio(page);
    expect(after.asset.meta?.clips.length ?? 0).toBeLessThan(clipCount);

    // Associate a supplemental GLB again through Asset > Associate animation asset.
    await page.getByLabel("选择要关联的动画资产").setInputFiles(UAL2_PATH);
    await expect.poll(async () => (await readStudio(page)).asset.associations.length, { timeout: 120_000 }).toBe(2);
    const reassociated = await readStudio(page);
    expect(reassociated.asset.meta?.clips.length ?? 0).toBeGreaterThan(after.asset.meta?.clips.length ?? 0);

    await page.getByRole("menuitem", { name: "资产" }).click();
    await page.getByRole("menuitem", { name: "全部移除关联动画" }).click();
    await expect.poll(async () => (await readStudio(page)).asset.associations.length).toBe(0);
    expect(errors).toEqual([]);
  });

  test("asks before discarding unsaved changes on File > New", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await openRightTab(page, /^参数$/);
    const impulse = stateContactInput(page, "X");
    await impulse.fill("32");
    await impulse.press("Enter");

    await page.getByRole("menuitem", { name: "文件" }).click();
    await page.getByRole("menuitem", { name: "新建" }).click();
    const dialog = page.getByRole("dialog", { name: "新建存档" });
    await expect(dialog).toBeVisible();
    await dialog.getByRole("button", { name: "取消" }).click();
    await expect(page.locator(".archive-name__text")).toHaveText("Demo");

    await page.getByRole("menuitem", { name: "文件" }).click();
    await page.getByRole("menuitem", { name: "新建" }).click();
    await page.getByRole("button", { name: "不保存" }).click();
    await expect(page.locator(".archive-name__text")).toHaveText("未命名存档");
  });
});

  test("clears local data from the File menu after confirmation", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await expect.poll(async () => (await readStudio(page)).archive.entries.length).toBeGreaterThan(0);

    page.once("dialog", (confirm) => void confirm.accept());
    await page.getByRole("menuitem", { name: "文件" }).click();
    await page.getByRole("menuitem", { name: "清除本地数据…", exact: true }).click();

    await expect.poll(async () => (await readStudio(page)).archive.entries.length).toBe(0);
    await expect(page.locator(".archive-name__text")).toHaveText("未命名存档");
  });