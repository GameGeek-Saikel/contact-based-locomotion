import { existsSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { expect, test } from "./fixtures";

const here = path.dirname(fileURLToPath(import.meta.url));
const standalonePath = path.resolve(here, "..", "dist-standalone", "locomotion-studio.html");

test.describe("single-file build", () => {
  test.skip(!existsSync(standalonePath), "run npm run build:standalone first");

  test("boots offline from the local filesystem without network requests", async ({ page }) => {
    const errors: string[] = [];
    const externalRequests: string[] = [];
    page.on("pageerror", (error) => errors.push(error.message));
    page.on("request", (request) => {
      const url = request.url();
      if (!url.startsWith("file" + ":" + "//") && !url.startsWith("data:") && !url.startsWith("blob:")) {
        externalRequests.push(url);
      }
    });
    await page.goto("file" + ":" + "///" + standalonePath.split(path.sep).join("/"));
    await expect(page.locator(".archive-name")).toBeVisible();
    await expect(page.locator(".archive-name__text")).toHaveText("未命名存档");
    await expect(page.getByRole("menubar", { name: "主菜单" })).toBeVisible();
    await expect(page.getByRole("heading", { name: "开始一个移动档案" })).toBeVisible();
    await page.getByRole("button", { name: "跳过" }).click();
    await expect(page.getByText(/拖放 FBX/).first()).toBeVisible();
    await expect(page.getByRole("button", { name: "加载 Demo 资产" }).first()).toBeVisible();
    await expect(page.getByText("未导入").first()).toBeVisible();

    // Demo/Assets is unreachable from the local-file protocol; the manual import flow remains.
    expect(errors).toEqual([]);
    expect(externalRequests).toEqual([]);
  });
});