#!/usr/bin/env node
/**
 * Isolation check: the tool must build and run without the parent repository.
 *
 * Scans source, config, scripts, and build output for project paths, absolute paths,
 * out-of-root imports, local dependencies, and runtime external requests. The optional
 * Demo/Assets bundle is the only parent-repository path the studio reads.
 */
import { readdir, readFile } from "node:fs/promises";
import { existsSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import {
  checkPackageJson,
  checkRelativeImport,
  collectImportSpecifiers,
  findTextViolations,
} from "./isolation-rules.mjs";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");

const SCAN_DIRS = ["src", "scripts", "e2e"];
const SCAN_FILES = [
  "index.html",
  "vite.config.ts",
  "vitest.config.ts",
  "playwright.config.ts",
  "tsconfig.json",
  "package.json",
  "README.md",
  "THIRD_PARTY_NOTICES.md",
  "ARCHITECTURE.md",
];
const BINARY_EXT = new Set([".glb", ".gltf", ".fbx", ".bin", ".png", ".jpg", ".jpeg", ".webp", ".ico", ".woff", ".woff2", ".ttf", ".wasm", ".zip", ".mp4"]);
const TEXT_EXT = new Set([".ts", ".tsx", ".js", ".mjs", ".cjs", ".json", ".css", ".html", ".md", ".txt", ".toml", ".yml", ".yaml", ".svg", ".map"]);

function kindOf(filePath) {
  if (filePath === "README.md" || filePath === "ARCHITECTURE.md") return "doc";
  if (filePath.startsWith("dist/") || filePath.startsWith("dist-standalone/")) return "build";
  return "source";
}

async function walk(dir, output) {
  let entries;
  try {
    entries = await readdir(dir, { withFileTypes: true });
  } catch {
    return;
  }
  for (const entry of entries) {
    if (entry.name === "node_modules" || entry.name === ".git") continue;
    const full = path.join(dir, entry.name);
    if (entry.isDirectory()) {
      await walk(full, output);
    } else if (entry.isFile()) {
      output.push(full);
    }
  }
}

async function collectFiles() {
  const files = [];
  for (const dir of SCAN_DIRS) {
    const full = path.join(root, dir);
    if (existsSync(full)) await walk(full, files);
  }
  for (const file of SCAN_FILES) {
    const full = path.join(root, file);
    if (existsSync(full)) files.push(full);
  }
  for (const distDir of ["dist", "dist-standalone"]) {
    const full = path.join(root, distDir);
    if (existsSync(full)) await walk(full, files);
  }
  return files;
}

const violations = [];

const pkgPath = path.join(root, "package.json");
if (existsSync(pkgPath)) {
  const pkg = JSON.parse(await readFile(pkgPath, "utf8"));
  violations.push(...checkPackageJson(pkg));
}

const files = await collectFiles();
let scanned = 0;
for (const file of files) {
  const relative = path.relative(root, file).split(path.sep).join("/");
  // The rule table itself lists every forbidden fragment; scanning it would always fail.
  if (relative === "scripts/isolation-rules.mjs") continue;
  const extension = path.extname(file).toLowerCase();
  if (BINARY_EXT.has(extension)) continue;
  if (!TEXT_EXT.has(extension)) continue;
  const text = await readFile(file, "utf8");
  scanned += 1;
  const entry = { path: relative, text, kind: kindOf(relative) };
  violations.push(...findTextViolations(entry, { root }));
  if (relative.startsWith("src/") || relative.startsWith("scripts/")) {
    for (const specifier of collectImportSpecifiers(text)) {
      const violation = checkRelativeImport(relative, specifier, root);
      if (violation !== null) violations.push(violation);
    }
  }
}

// The build must use a relative base so dist/ works from any static path.
const viteConfigPath = path.join(root, "vite.config.ts");
if (existsSync(viteConfigPath)) {
  const viteConfig = await readFile(viteConfigPath, "utf8");
  if (!/base:\s*"\.\/"/.test(viteConfig)) {
    violations.push('vite.config.ts: base must be "./" so build output is relocatable');
  }
}

// The standalone document must not load sibling files.
const standalonePath = path.join(root, "dist-standalone", "locomotion-studio.html");
if (existsSync(standalonePath)) {
  const html = await readFile(standalonePath, "utf8");
  if (/<script[^>]+src=["'][^"']+["']/i.test(html)) {
    violations.push("dist-standalone/locomotion-studio.html: loads an external script file");
  }
  if (/<link[^>]+rel=["']stylesheet["'][^>]+href=["'](?!data:)/i.test(html)) {
    violations.push("dist-standalone/locomotion-studio.html: loads an external stylesheet");
  }
}

if (violations.length > 0) {
  console.error("Isolation check failed with " + violations.length + " violation(s):");
  for (const violation of violations) console.error("  - " + violation);
  process.exit(1);
}

const distCount = files.filter(
  (file) => file.includes(path.sep + "dist" + path.sep) || file.includes(path.sep + "dist-standalone" + path.sep),
).length;
console.log("Isolation check passed.");
console.log("  scanned " + scanned + " text file(s), " + files.length + " file(s) total (" + distCount + " in build output)");
console.log("  no project paths, absolute paths, out-of-root imports, local dependencies, or external requests");
