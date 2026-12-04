import { expect, test } from "@playwright/test";

/** English is the first-run default, and the switch persists across reloads. */
test("defaults to English and switches to Chinese", async ({ page }) => {
  // A fresh Playwright context already has empty storage, so the first visit is the default.
  await page.goto("/");

  const englishDialog = page.getByRole("dialog", { name: "Start" });
  await expect(englishDialog).toBeVisible({ timeout: 30_000 });
  await expect(englishDialog.getByRole("heading", { name: "Start a locomotion profile" })).toBeVisible();
  await expect(englishDialog.getByRole("button", { name: "Load Demo Assets" })).toBeVisible();
  await expect(page.locator("html")).toHaveAttribute("lang", "en-US");

  await englishDialog.getByRole("button", { name: "Language" }).click();
  await page.getByRole("menuitemradio", { name: "中文" }).click();

  const chineseDialog = page.getByRole("dialog", { name: "开始" });
  await expect(chineseDialog.getByRole("heading", { name: "开始一个移动档案" })).toBeVisible();
  await expect(page.locator("html")).toHaveAttribute("lang", "zh-CN");

  await page.reload();
  await expect(page.getByRole("dialog", { name: "开始" })).toBeVisible({ timeout: 30_000 });
});
