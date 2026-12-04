import { expect, test } from "./fixtures";
import { collectConsoleErrors, loadDemoAndAnalyze, openLeftTab, readPlayback, readStudio } from "./helpers";

test.describe("studio shell", () => {
  test("renders the four regions with a clean console", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await page.goto("/");
    await expect(page.getByRole("dialog", { name: "开始" })).toBeVisible();
    await page.getByRole("button", { name: "跳过" }).click();
    await expect(page.locator(".archive-name")).toBeVisible();
    await expect(page.locator(".archive-name__text")).toHaveText("未命名存档");
    await expect(page.getByRole("menubar", { name: "主菜单" })).toBeVisible();
    await expect(page.getByRole("button", { name: /导入资产|导入中|加载 Demo 资产/ }).first()).toBeVisible();
    await expect(page.getByRole("main")).toBeVisible();
    await expect(page.getByRole("complementary", { name: "调试与数据面板" })).toBeVisible();
    await expect(page.getByRole("complementary", { name: "移动参数面板" })).toBeVisible();
    await expect(page.getByRole("slider", { name: "时间轴定位" })).toHaveCount(1);
    await expect(page.locator(".status-save")).toHaveText(/就绪|保存中|已保存/);
    const widths = await page.evaluate(() => {
      const widthOf = (selector: string): number | null => {
        const element = document.querySelector(selector);
        return element === null ? null : element.getBoundingClientRect().width;
      };
      return { left: widthOf(".panel--left"), right: widthOf(".panel--right"), rail: widthOf(".timeline__rail") };
    });
    if (widths.left === null || widths.right === null || widths.rail === null) {
      throw new Error("missing layout region");
    }
    expect(widths.left).toBe(widths.right);
    expect(widths.right).toBe(widths.rail);
    expect(widths.rail).toBeCloseTo(360, 1);
    expect(errors).toEqual([]);
  });

  test("loads the demo UAL bundle from the start dialog and analyzes Walk_Fwd_Loop", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);
    const state = await readStudio(page);
    expect(state.asset.meta?.name).toBe("UAL1 + UAL2 + UAL_Expanded");
    expect(state.asset.meta?.clips.length ?? 0).toBe(256);
    expect(state.asset.meta?.boneCount ?? 0).toBe(65);
    expect(state.clip.name).toBe("Walk_Fwd_Loop");
    expect(state.analysis.result?.metrics.sampleCount ?? 0).toBeGreaterThan(100);
    expect(state.analysis.result?.contacts.length ?? 0).toBeGreaterThanOrEqual(2);
    expect(state.analysis.result?.confidence.level).not.toBe("low");
    expect(state.rig.mapping.leftFoot?.bone).not.toBeNull();
    expect(errors).toEqual([]);
  });

  test("corrects the loop classification from the analysis tab", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);
    await openLeftTab(page, /分析/);
    const select = page.getByLabel("动画类型", { exact: true });
    await expect(select).toBeVisible();
    await select.selectOption("once");
    await expect
      .poll(async () => (await readStudio(page)).clipLoopOverrides["Walk_Fwd_Loop"], { timeout: 60_000 })
      .toBe("once");
    await expect
      .poll(async () => (await readStudio(page)).analysis.result?.loop.source, { timeout: 60_000 })
      .toBe("manual");
    const forced = await readStudio(page);
    expect(forced.clip.loop).toBe(false);
    expect(forced.playback.loopMode).toBe("once");
    expect(forced.analysis.result?.loop.mode).toBe("once");

    await select.selectOption("auto");
    await expect
      .poll(async () => (await readStudio(page)).clipLoopOverrides["Walk_Fwd_Loop"], { timeout: 60_000 })
      .toBeUndefined();
    await expect
      .poll(async () => (await readStudio(page)).analysis.result?.loop.source, { timeout: 60_000 })
      .toBe("auto");
    const restored = await readStudio(page);
    expect(restored.clip.loop).toBe(true);
    expect(restored.playback.loopMode).toBe("loop");
    expect(restored.analysis.result?.loop.mode).toBe("loop");
    expect(errors).toEqual([]);
  });

  test("shows the current animation name in the preview", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);
    const label = page.getByRole("status", { name: /当前预览动画：Walk_Fwd_Loop/ });
    await expect(label).toBeVisible();
    await expect(label).toContainText("Walk_Fwd_Loop");
    await page.getByRole("option", { name: /^Jog_Fwd_Loop/ }).click();
    await expect(page.getByRole("status", { name: /当前预览动画：Jog_Fwd_Loop/ })).toBeVisible();
    expect((await readStudio(page)).clip.name).toBe("Jog_Fwd_Loop");
    expect(errors).toEqual([]);
  });

  test("filters the animation rail to demo clips", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await expect(page.locator(".timeline__rail-item")).toHaveCount(26);

    await page.getByRole("button", { name: "筛选动画" }).click();
    await expect(page.locator(".timeline__rail-filter-demo-count")).toHaveText("26");
    await expect(page.locator(".timeline__rail-filter-count")).toHaveText("显示 26 / 256");

    await page.locator(".timeline__rail-filter-demo input").uncheck();
    await expect(page.locator(".timeline__rail-filter-count")).toHaveText("显示 256 / 256");
    await expect(page.locator(".timeline__rail-item")).toHaveCount(256);

    await page.locator(".timeline__rail-filter-demo input").check();
    await expect(page.locator(".timeline__rail-filter-count")).toHaveText("显示 26 / 256");
    await page.keyboard.press("Escape");
    await page.locator(".timeline__rail-search-input").fill("Walk");
    await expect(page.locator(".timeline__rail-item")).toHaveCount(8);
  });

  test("changes playback speed from the speed sheet", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    await page.locator(".timeline__speed-trigger").click();
    await expect(page.getByRole("dialog", { name: "播放速度" })).toBeVisible();
    await page.getByRole("button", { name: "播放速度 2 倍" }).click();
    await expect(page.locator(".timeline__speed-trigger")).toContainText("2×");
    await page.keyboard.press("Escape");
    await expect(page.locator(".timeline__speed-panel")).toHaveCount(0);
  });

  test("resizes the animation rail with its splitter", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    const rail = page.locator(".timeline__rail");
    const before = await rail.boundingBox();
    await page.getByRole("separator", { name: "调整动画栏宽度" }).focus();
    await page.keyboard.press("ArrowRight");
    await expect.poll(async () => (await rail.boundingBox())?.width ?? 0).toBeGreaterThan(before?.width ?? 0);
  });

  test("snaps the playhead to contact boundaries and releases with Alt", async ({ page }) => {
    await loadDemoAndAnalyze(page);
    const state = await readStudio(page);
    const contact = state.analysis.result?.contacts[0];
    expect(contact).toBeTruthy();
    const box = await page.locator(".timeline__tracks").boundingBox();
    if (box === null || contact === undefined) throw new Error("timeline box or contact missing");
    // Click five pixels past the boundary; the playhead should land exactly on it.
    const x = box.x + (contact.startTime / state.clip.duration) * box.width + 5;
    const y = box.y + box.height / 2;
    await page.mouse.click(x, y);
    await expect.poll(async () => (await readPlayback(page)).time).toBeCloseTo(contact.startTime, 3);

    await page.keyboard.down("Alt");
    await page.mouse.click(x, y);
    await page.keyboard.up("Alt");
    const loose = (await readPlayback(page)).time;
    expect(Math.abs(loose - contact.startTime)).toBeGreaterThan(0.001);
  });

  test("cycles the preview ground grid resolution", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);
    const button = page.getByRole("button", { name: "切换地面网格分辨率" });
    const before = (await readStudio(page)).preview.gridCellSizeM;
    await button.click();
    const after = (await readStudio(page)).preview.gridCellSizeM;
    expect(after).not.toBe(before);
    expect([0.1, 0.25, 0.5, 1]).toContain(after);
    await expect(button).toHaveAttribute("title", new RegExp(String(after).replace(".", "\\.")));
    expect(errors).toEqual([]);
  });

  test("toggles the preview reference axes from the viewport menu", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);
    await page.getByRole("button", { name: "预览选项" }).click();
    const item = page.getByRole("menuitemcheckbox", { name: "参考轴" });
    await expect(item).toHaveAttribute("aria-checked", "true");
    await item.click();
    await expect(item).toHaveAttribute("aria-checked", "false");
    expect((await readStudio(page)).preview.showWorldAxes).toBe(false);
    await page.keyboard.press("Escape");
    await expect(page.locator(".viewport-menu")).toHaveCount(0);
    expect(errors).toEqual([]);
  });

  test("toggles preview display options from the menu", async ({ page }) => {
    const errors = collectConsoleErrors(page);
    await loadDemoAndAnalyze(page);
    await page.getByRole("button", { name: "预览选项" }).click();
    for (const name of ["模型方向", "地面网格", "无光照", "骨骼", "正交视图"]) {
      await page.getByRole("menuitemcheckbox", { name }).click();
    }
    const state = await readStudio(page);
    expect(state.preview.showModelAxes).toBe(true);
    expect(state.preview.showGroundGrid).toBe(false);
    expect(state.preview.unlitRendering).toBe(true);
    expect(state.preview.showBones).toBe(true);
    expect(state.preview.orthographicView).toBe(true);
    await page.keyboard.press("Escape");
    await expect(page.locator(".viewport-menu")).toHaveCount(0);
    expect(errors).toEqual([]);
  });

  test("resizes the preview drawing buffer inside the render frame", async ({ page }) => {
    // ResizeObserver callbacks run after the frame callbacks but before the paint. Resizing the
    // drawing buffer there clears a canvas that was just drawn, so the preview composites black
    // for every drag step. This probe records any viewport-canvas backing-store write that does
    // not happen inside an animation frame.
    await page.addInitScript(() => {
      interface ResizeProbe {
        armed: boolean;
        depth: number;
        outside: number;
      }
      const probe: ResizeProbe = { armed: false, depth: 0, outside: 0 };
      (window as unknown as { __resizeProbe: ResizeProbe }).__resizeProbe = probe;
      const raf = window.requestAnimationFrame.bind(window);
      window.requestAnimationFrame = (callback: FrameRequestCallback): number =>
        raf((time) => {
          probe.depth += 1;
          try {
            callback(time);
          } finally {
            probe.depth -= 1;
          }
        });
      const descriptor = Object.getOwnPropertyDescriptor(HTMLCanvasElement.prototype, "width");
      const getWidth = descriptor?.get;
      const setWidth = descriptor?.set;
      if (getWidth === undefined || setWidth === undefined) return;
      Object.defineProperty(HTMLCanvasElement.prototype, "width", {
        configurable: true,
        get(this: HTMLCanvasElement): number {
          return getWidth.call(this) as number;
        },
        set(this: HTMLCanvasElement, value: number) {
          if (probe.armed && probe.depth === 0 && this.classList.contains("viewport-canvas")) {
            probe.outside += 1;
          }
          setWidth.call(this, value);
        },
      });
    });
    await loadDemoAndAnalyze(page);
    await page.evaluate(() => {
      (window as unknown as { __resizeProbe: { armed: boolean } }).__resizeProbe.armed = true;
    });
    const splitter = page.getByRole("separator", { name: "调整调试面板宽度" });
    const box = await splitter.boundingBox();
    if (box === null) throw new Error("panel splitter has no box");
    const x = box.x + box.width / 2;
    const y = box.y + box.height / 2;
    await page.mouse.move(x, y);
    await page.mouse.down();
    for (let step = 1; step <= 12; step += 1) {
      await page.mouse.move(x + step * 6, y);
      await page.waitForTimeout(16);
    }
    await page.mouse.up();
    await expect
      .poll(async () =>
        page.evaluate(() => {
          const canvas = document.querySelector<HTMLCanvasElement>(".viewport-canvas");
          if (canvas === null) return false;
          const ratio = Math.min(Math.max(window.devicePixelRatio || 1, 1), 2);
          return (
            canvas.width === Math.floor(canvas.clientWidth * ratio) &&
            canvas.height === Math.floor(canvas.clientHeight * ratio)
          );
        }),
      )
      .toBe(true);
    const outsideWrites = await page.evaluate(() => {
      const probe = (window as unknown as { __resizeProbe: { armed: boolean; outside: number } }).__resizeProbe;
      probe.armed = false;
      return probe.outside;
    });
    expect(outsideWrites).toBe(0);
  });
});