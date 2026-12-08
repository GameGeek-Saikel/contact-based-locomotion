#!/usr/bin/env node
/**
 * Capture the README screenshots for the CBL Parameter Studio.
 *
 * Usage: node scripts/capture-readme.mjs <en-US|zh-CN> [outDir]
 * The dev server must already be running (default http://127.0.0.1:5273/).
 *
 * The output mirrors the implemented surface: overview, contact curves, and debug overlays.
 */
import { mkdir } from "node:fs/promises";
import path from "node:path";
import { chromium } from "@playwright/test";

const locale = process.argv[2] === "zh-CN" ? "zh-CN" : "en-US";
const suffix = locale === "zh-CN" ? "zh" : "en";
const url = process.env.CBL_STUDIO_URL ?? "http://127.0.0.1:5273/";
const outDir = path.resolve(process.argv[3] ?? "../Docs/Assets/readme");
await mkdir(outDir, { recursive: true });

const labels = {
  "en-US": {
    dialog: "Start",
    load: "Load Demo Assets",
    chart: "Analysis charts",
    next: "Next chart",
  },
  "zh-CN": {
    dialog: "开始",
    load: "载入 Demo 资产",
    chart: "分析曲线",
    next: "下一张曲线",
  },
}[locale];

const viewport = (process.env.CBL_STUDIO_VIEWPORT ?? "1440x900")
  .split("x")
  .map((value) => Number.parseInt(value, 10));
const browser = await chromium.launch({ channel: "msedge" });
const page = await browser.newPage({ viewport: { width: viewport[0], height: viewport[1] }, deviceScaleFactor: 1 });
const errors = [];
page.on("pageerror", (error) => errors.push(error.message));
page.on("console", (message) => {
  if (message.type() === "error") errors.push(message.text());
});

await page.addInitScript((code) => {
  window.localStorage.setItem("cbl-studio.locale", code);
}, locale);

async function shot(name) {
  await page.waitForTimeout(700);
  await page.screenshot({ path: path.join(outDir, name + "-" + suffix + ".png") });
  console.log("captured " + name + "-" + suffix);
}

await page.goto(url);
const dialog = page.getByRole("dialog", { name: labels.dialog });
await dialog.getByRole("button", { name: labels.load }).click();
await page.waitForFunction(() => window.__studio?.getState().asset.status === "ready", undefined, { timeout: 180_000 });
await page.waitForFunction(() => window.__studio?.getState().analysis.status === "ready", undefined, { timeout: 180_000 });
await page.waitForTimeout(1500);

// Overview: analysis on the left, parameters on the right, timeline under the viewport.
await page.evaluate(() => {
  window.__studio.getState().setLeftTab("analysis");
  window.__studio.getState().setRightTab("params");
  window.__studio.getState().setDebugBarExpanded(false);
});
await shot("studio-overview");

// Contact curves: expand the viewport analysis chart and advance to the foot-path chart.
const chart = page.getByRole("button", { name: labels.chart });
if ((await chart.count()) > 0) {
  await chart.first().click();
  await page.waitForTimeout(400);
}
for (let index = 0; index < 2; index += 1) {
  const next = page.getByRole("button", { name: labels.next });
  if ((await next.count()) > 0) {
    await next.first().click();
    await page.waitForTimeout(300);
  }
}
await shot("studio-curves");
await page.keyboard.press("Escape");
await page.waitForTimeout(300);

// Debug overlays: contact decals, foot trails, slip, and authored impulse.
await page.evaluate(() => {
  const state = window.__studio.getState();
  const wanted = ["initialContactDecal", "footTrajectory", "slipTrajectory", "driveImpulse"];
  for (const key of wanted) {
    if (!state.ui.debugPreviews[key]) state.toggleDebugPreview(key);
  }
  // Collapse the menu so the overlays, not the checklist, are the subject.
  state.setDebugBarExpanded(false);
});
await shot("studio-debug");

console.log(errors.length === 0 ? "no console errors" : "console errors: " + errors.join(" | "));
await browser.close();
