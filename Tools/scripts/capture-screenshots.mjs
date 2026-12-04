#!/usr/bin/env node
/**
 * Capture the screenshots used by README.md.
 *
 * Usage: node scripts/capture-screenshots.mjs [base-url]
 * The dev server must already be running (default http://127.0.0.1:5273/).
 */
import { mkdir } from "node:fs/promises";
import path from "node:path";
import { chromium } from "@playwright/test";

const url = process.argv[2] ?? "http://127.0.0.1:5273/";
const outDir = path.resolve("Docs/screenshots");
await mkdir(outDir, { recursive: true });

const browser = await chromium.launch({ channel: "msedge" });
const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 1 });
const errors = [];
page.on("pageerror", (error) => errors.push(error.message));
page.on("console", (message) => {
  if (message.type() === "error") errors.push(message.text());
});

async function shot(name) {
  await page.waitForTimeout(600);
  await page.screenshot({ path: path.join(outDir, name + ".png") });
  console.log("captured " + name);
}

async function clickTab(name) {
  const tab = page.getByRole("tab", { name });
  if (await tab.count() > 0) {
    await tab.first().click();
    return true;
  }
  const button = page.getByRole("button", { name });
  if (await button.count() > 0) {
    await button.first().click();
    return true;
  }
  return false;
}

await page.goto(url);
await page.getByRole("dialog", { name: "开始" }).getByRole("button", { name: "载入 Demo 资产" }).click();
await page.waitForFunction(
  () => window.__studio?.getState().asset.status === "ready",
  undefined,
  { timeout: 180_000 },
);
await page.waitForFunction(
  () => window.__studio?.getState().analysis.status === "ready",
  undefined,
  { timeout: 180_000 },
);
await page.waitForTimeout(1200);
await shot("01-overview");

if (await clickTab("分析")) await shot("02-analysis");
if (await clickTab("参数")) await shot("03-parameter-panel");

const chartToggle = page.getByRole("button", { name: /分析曲线/ });
if (await chartToggle.count() > 0) {
  await chartToggle.first().click();
  await page.getByRole("button", { name: "下一张曲线" }).click();
  await page.getByRole("button", { name: "下一张曲线" }).click();
  await shot("08-viewport-chart");
  await page.keyboard.press("Escape");
}

await page.getByRole("menuitem", { name: "文件" }).click();
await shot("07-menubar-file");
await page.keyboard.press("Escape");

await page.getByRole("menuitem", { name: "文件" }).click();
await page.getByRole("menuitem", { name: "打开…" }).click();
await shot("06-archive-menu");

console.log(errors.length === 0 ? "no console errors" : "console errors: " + errors.join(" | "));
await browser.close();
