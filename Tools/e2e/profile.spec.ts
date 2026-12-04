import { expect, test } from "./fixtures";
import { loadDemoAndAnalyze, numberInputByLabel, openRightTab, readStudio, stateContactInput } from "./helpers";

test.describe("CBL profile authoring", () => {
  test("edits a parameter and rejects an invalid number", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    const before = await readStudio(page);
    expect(before.profile.character.mass).toBeCloseTo(80, 1);

    const numberInput = numberInputByLabel(page, "质量");
    await numberInput.fill("999");
    await numberInput.press("Enter");
    await expect(numberInput).toHaveAttribute("aria-invalid", "true");
    await numberInput.fill("90");
    await numberInput.press("Enter");
    await expect.poll(async () => (await readStudio(page)).profile.character.mass).toBeCloseTo(90, 2);
  });

  test("hints on row hover, keeps the unit inside the input, and scrubs by dragging", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await expect(page.getByRole("tooltip")).toHaveCount(0);

    const mass = numberInputByLabel(page, "质量");
    const massRow = page.locator(".pp-param-row").filter({ has: mass }).first();
    await expect(massRow.locator(".ctl-field-unit-inline")).toHaveText("kg");
    await expect(mass).toHaveValue("80.0");

    const box = await mass.boundingBox();
    if (box === null) throw new Error("mass input has no box");
    await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
    await expect(page.getByRole("tooltip")).toContainText("mass");

    await page.mouse.move(box.x + 6, box.y + box.height / 2);
    await page.mouse.down();
    await page.mouse.move(box.x + 46, box.y + box.height / 2, { steps: 8 });
    await page.mouse.up();
    await expect.poll(async () => (await readStudio(page)).profile.character.mass).toBeCloseTo(90, 1);
  });

  test("shows a row reset only while the row differs from its default", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    const mass = numberInputByLabel(page, "质量");
    await expect(page.locator(".ctl-reset")).toHaveCount(0);

    await mass.fill("90");
    await mass.press("Enter");
    await expect(page.locator(".ctl-reset")).toHaveCount(1);
    await expect(page.locator(".ctl-reset").first()).toHaveAttribute("aria-label", /重置「质量」/);

    await page.locator(".ctl-reset").first().click();
    await expect.poll(async () => (await readStudio(page)).profile.character.mass).toBeCloseTo(80, 2);
    await expect(page.locator(".ctl-reset")).toHaveCount(0);
  });

  test("keeps export enabled when a design check flags a row", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    const impulseInput = stateContactInput(page, "X");
    await impulseInput.fill("400");
    await impulseInput.press("Enter");

    await openRightTab(page, /^导出$/);
    await expect(page.getByRole("button", { name: "导出文件" })).toBeEnabled();
    const advisory = page.locator(".pp-export-checkline");
    await expect(advisory).toContainText(/设计检查：\d+ 个(问题|警告)/);
    await advisory.getByRole("button", { name: "查看", exact: true }).click();
    const dialog = page.getByRole("dialog", { name: "设计检查" });
    await expect(dialog).toBeVisible();
    await expect(dialog).toContainText("不影响导出");
    await dialog.getByRole("button", { name: "关闭", exact: true }).click();

    await openRightTab(page, /^参数$/);
    await impulseInput.fill("30");
    await impulseInput.press("Enter");
    await openRightTab(page, /^导出$/);
    await expect(page.getByRole("button", { name: "导出文件" })).toBeEnabled();
    await expect(page.locator(".pp-export-checkline--error")).toHaveCount(0);
  });

  test("searches, filters, and selects all export animations", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await openRightTab(page, /^导出$/);

    await expect(page.getByLabel("导出名称")).toHaveValue("Demo");
    await expect(page.locator(".pp-export-name-suffix")).toHaveText(".toml");
    await expect(page.locator(".pp-export-path-value")).toHaveText("选择文件夹…");
    await expect(page.locator(".pp-export-row")).toHaveCount(1);

    const selectAll = page.getByLabel("全选导出动画");
    await expect(selectAll).toBeChecked();
    await selectAll.click();
    await expect(selectAll).not.toBeChecked();
    await expect(page.getByRole("button", { name: "导出文件", exact: true })).toBeDisabled();
    await selectAll.click();
    await expect(selectAll).toBeChecked();
    await expect(page.getByRole("button", { name: "导出文件", exact: true })).toBeEnabled();

    const search = page.getByLabel("搜索导出动画");
    await search.fill("no-such-clip");
    await expect(page.locator(".pp-export-row")).toHaveCount(0);
    await expect(page.getByText("没有匹配的动画。")).toBeVisible();
    await search.fill("walk");
    await expect(page.locator(".pp-export-row")).toHaveCount(1);

    await page.getByRole("button", { name: "筛选导出动画", exact: true }).click();
    const filter = page.getByRole("group", { name: "导出筛选" });
    await expect(filter).toBeVisible();
    await expect(filter.getByRole("checkbox").first()).toBeChecked();
  });

  test("exports the profile TOML and round-trips the session JSON", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await openRightTab(page, /^导出$/);

    // The folder picker only returns a directory handle; the file is created on export.
    await page.evaluate(() => {
      const target = window as unknown as {
        __exportedText?: string;
        __exportWrites?: number;
        __created?: number;
        showDirectoryPicker?: () => Promise<unknown>;
      };
      target.__exportedText = "";
      target.__exportWrites = 0;
      target.__created = 0;
      target.showDirectoryPicker = async () => ({
        name: "e2e-folder",
        getFileHandle: async (name: string) => {
          target.__created = (target.__created ?? 0) + 1;
          return {
            name,
            createWritable: async () => ({
              write: async (text: string) => {
                target.__exportedText = text;
                target.__exportWrites = (target.__exportWrites ?? 0) + 1;
              },
              close: async () => {},
            }),
          };
        },
      });
    });

    // The two stacked rows edit the name and choose the folder independently.
    await page.getByLabel("导出名称").fill("e2e-profile");
    await page.locator(".pp-export-path").click();
    await expect(page.locator(".pp-export-path-value")).toHaveText("e2e-folder");
    expect(await page.evaluate(() => (window as unknown as { __created?: number }).__created ?? 0)).toBe(0);

    await page.getByRole("button", { name: "导出文件" }).click();
    expect(await page.evaluate(() => (window as unknown as { __created?: number }).__created ?? 0)).toBe(1);
    expect(await page.evaluate(() => (window as unknown as { __exportWrites?: number }).__exportWrites ?? 0)).toBe(1);
    const text = await page.evaluate(() => (window as unknown as { __exportedText?: string }).__exportedText ?? "");
    expect(text).toContain("# CBL profile generated by CBL Parameter Studio");
    expect(text).toContain('format = "cbl.profile"');
    expect(text).toContain("[character]");
    expect(text).toContain('[anim."Walk_Fwd_Loop".left.0]');
    expect(text).toContain("onset");
    expect(text).toContain("impulse");
    expect(text).not.toContain("C" + ":" + String.fromCharCode(92));

    const fs = await import("node:fs/promises");
    await page.getByRole("menuitem", { name: "文件" }).click();
    const sessionDownload = page.waitForEvent("download");
    await page.getByRole("menuitem", { name: "导出工作台会话…", exact: true }).click();
    const session = await sessionDownload;
    const sessionPath = await session.path();
    const sessionText = await fs.readFile(sessionPath as string, "utf8");
    const document = JSON.parse(sessionText) as {
      schema: string;
      units: Record<string, string>;
      profile: unknown;
      clipLoopOverrides: Record<string, string>;
    };
    expect(document.schema).toBe("locomotion-studio/2.0");
    expect(document.units.length).toBe("m");
    expect(document.profile).toBeTruthy();
    expect(document.clipLoopOverrides).toEqual({});

    // Change a value, then restore it from the downloaded session file.
    await openRightTab(page, /^参数$/);
    const beforeEdit = await readStudio(page);
    const exportedImpulse = beforeEdit.profile.animations.find(
      (animation) => animation.animId === "Walk_Fwd_Loop",
    )?.contacts[0]?.impulse[0] ?? 0;
    expect(exportedImpulse).toBeGreaterThan(0);
    const impulseInput = stateContactInput(page, "X");
    await impulseInput.fill("11");
    await impulseInput.press("Enter");
    await openRightTab(page, /^导出$/);
    await page.getByLabel("选择工作台会话").setInputFiles(sessionPath as string);
    await expect(page.getByText(/已导入存档|已恢复/).first()).toBeVisible();
    const restored = await readStudio(page);
    const walk = restored.profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    expect(walk?.contacts[0]?.impulse[0]).toBeCloseTo(exportedImpulse, 2);
  });

  test("restores the parameters of the same asset after a reload", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    const impulseInput = stateContactInput(page, "X");
    await impulseInput.fill("36");
    await impulseInput.press("Enter");
    await expect.poll(async () => (await readStudio(page)).profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop")?.contacts[0]?.impulse[0]).toBeCloseTo(36, 2);
    // Wait for the debounced autosave, then reload and re-import the same asset.
    await page.waitForTimeout(2500);
    await page.reload();
    await loadDemoAndAnalyze(page, false);
    const restored = await readStudio(page);
    const walk = restored.profile.animations.find((animation) => animation.animId === "Walk_Fwd_Loop");
    expect(walk?.contacts[0]?.impulse[0]).toBeCloseTo(36, 2);
  });
});