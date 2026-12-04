#!/usr/bin/env node
/**
 * Finish the standalone build: verify the single-file document and rename it.
 *
 * vite --mode standalone writes dist-standalone/index.html with scripts, styles, workers, and
 * assets inlined. This step enforces that contract and publishes locomotion-studio.html.
 */
import { readFile, writeFile, rm, readdir } from "node:fs/promises";
import { existsSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const outDir = path.join(root, "dist-standalone");
const sourcePath = path.join(outDir, "index.html");
const targetPath = path.join(outDir, "locomotion-studio.html");

if (!existsSync(sourcePath)) {
  console.error("dist-standalone/index.html is missing. Run vite --mode standalone first.");
  process.exit(1);
}

const html = await readFile(sourcePath, "utf8");
const problems = [];

const externalScript = /<script[^>]*\ssrc=["']([^"']+)["']/gi;
let match;
while ((match = externalScript.exec(html)) !== null) {
  if (!String(match[1]).startsWith("data:")) problems.push("external script: " + match[1]);
}
const externalStyle = /<link[^>]*\shref=["']([^"']+)["']/gi;
while ((match = externalStyle.exec(html)) !== null) {
  const href = String(match[1]);
  if (!href.startsWith("data:") && !href.startsWith("#")) problems.push("external stylesheet: " + href);
}
const modulepreload = /<link[^>]*rel=["']modulepreload["']/i;
if (modulepreload.test(html)) problems.push("modulepreload link present; the document is not self-contained");

if (problems.length > 0) {
  console.error("Standalone build is not self-contained:");
  for (const problem of problems) console.error("  - " + problem);
  process.exit(1);
}

if (!html.includes("<!doctype html>") && !html.includes("<!DOCTYPE html>")) {
  console.error("Standalone build has no doctype.");
  process.exit(1);
}

await writeFile(targetPath, html, "utf8");
await rm(sourcePath, { force: true });

// Any remaining emitted file would be a silently broken dependency of the single html.
const leftovers = (await readdir(outDir)).filter((name) => name !== "locomotion-studio.html");
if (leftovers.length > 0) {
  console.error("Standalone output directory still contains files that are not inlined:");
  for (const name of leftovers) console.error("  - " + name);
  process.exit(1);
}

const sizeMb = (Buffer.byteLength(html, "utf8") / (1024 * 1024)).toFixed(2);
console.log("Standalone build ready: dist-standalone/locomotion-studio.html (" + sizeMb + " MB)");
console.log("Open it directly with a browser; it needs no server and no network.");
