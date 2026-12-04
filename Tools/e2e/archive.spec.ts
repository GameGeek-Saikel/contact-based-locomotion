import { expect, test } from "./fixtures";
import { collectConsoleErrors, loadDemoAndAnalyze, openRightTab, readStudio, stateContactInput } from "./helpers";

test.describe("menu bar and named archives", () => {
  test("saves, switches, renames, and deletes named archives from the menus", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);
    await expect.poll(async () => (await readStudio(page)).archive.id).not.toBeNull();

    const first = (await readStudio(page)).archive;
    expect(first.name).toBe("Demo");
    expect(first.entries.some((entry) => entry.id === first.id)).toBe(true);

    // Ctrl+S writes the active archive even while a numeric input holds focus.
    await openRightTab(page, /^参数$/);
    const impulse = stateContactInput(page, "X");
    await impulse.fill("31");
    await impulse.press("Enter");
    await page.keyboard.press("Control+s");
    await expect(page.locator(".status-save")).toHaveText(/已保存/);

    await page.getByRole("menuitem", { name: "文件" }).click();
    await page.getByRole("menuitem", { name: "另存为…" }).click();
    const dialog = page.getByRole("dialog", { name: "存档管理" });
    await expect(dialog).toBeVisible();
    await dialog.getByLabel("新存档名称").fill("e2e 存档");
    await dialog.getByRole("button", { name: "另存为", exact: true }).click();
    await expect(page.locator(".archive-name__text")).toHaveText("e2e 存档");
    await expect.poll(async () => (await readStudio(page)).archive.entries.length).toBe(2);

    await page.getByRole("menuitem", { name: "文件" }).click();
    const downloadPromise = page.waitForEvent("download");
    await page.getByRole("menuitem", { name: "导出工作台会话…", exact: true }).click();
    const download = await downloadPromise;
    expect(download.suggestedFilename()).toBe("e2e 存档.json");

    await page.getByRole("menuitem", { name: "文件" }).click();
    await page.getByRole("menuitem", { name: "打开…" }).click();
    const openDialog = page.getByRole("dialog", { name: "存档管理" });
    await openDialog.getByRole("button", { name: "打开存档 Demo" }).click();
    await expect(page.locator(".archive-name__text")).toHaveText("Demo");

    await page.reload();
    await page.getByRole("button", { name: "跳过" }).click();
    await expect(page.locator(".archive-name__text")).toHaveText("Demo");
    await expect.poll(async () => (await readStudio(page)).archive.name).toBe("Demo");

    await page.getByRole("menuitem", { name: "文件" }).click();
    await page.getByRole("menuitem", { name: "打开…" }).click();
    const manageDialog = page.getByRole("dialog", { name: "存档管理" });
    await manageDialog.getByRole("button", { name: "重命名存档 Demo" }).click();
    await manageDialog.getByLabel("重命名存档 Demo").fill("重命名存档");
    await manageDialog.getByRole("button", { name: "确定" }).click();
    await expect(page.locator(".archive-name__text")).toHaveText("重命名存档");

    page.once("dialog", (confirm) => void confirm.accept());
    await manageDialog.getByRole("button", { name: "删除存档 重命名存档" }).click();
    await expect.poll(async () => (await readStudio(page)).archive.entries.length).toBe(1);
    await expect(page.locator(".archive-name__text")).toHaveText("未命名存档");
    expect(errors).toEqual([]);
  });

  test("migrates a legacy demo archive name to Demo", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await expect.poll(async () => (await readStudio(page)).archive.name).toBe("Demo");
    await expect.poll(async () => (await readStudio(page)).archive.id).not.toBeNull();

    await page.evaluate(() => {
      const itemKey = Object.keys(window.localStorage).find((key) => key.startsWith("locomotion-studio/archive/item/"));
      if (itemKey === undefined) throw new Error("archive item is missing");
      const item = JSON.parse(window.localStorage.getItem(itemKey) ?? "{}") as { name?: string };
      const legacy = "locomotion-session-UAL1 + UAL2 + UAL_Expanded";
      item.name = legacy;
      window.localStorage.setItem(itemKey, JSON.stringify(item));
      const indexPath = "locomotion-studio/archive/index";
      const index = JSON.parse(window.localStorage.getItem(indexPath) ?? "[]") as Array<{ name?: string }>;
      if (index[0] !== undefined) index[0].name = legacy;
      window.localStorage.setItem(indexPath, JSON.stringify(index));
    });

    await page.reload();
    await page.getByRole("button", { name: "跳过" }).click();
    await expect(page.locator(".archive-name__text")).toHaveText("Demo");
  });
});