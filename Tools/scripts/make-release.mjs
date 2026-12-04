#!/usr/bin/env node
/**
 * Build the release zip: the single-file app, the static build, the CC0 demo assets, and the
 * required documents.
 *
 * The zip writer is dependency-free so the release step stays portable and deterministic.
 */
import { readFile, writeFile, mkdir, rm, readdir, stat } from "node:fs/promises";
import { existsSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { deflateRawSync } from "node:zlib";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const releaseDir = path.join(root, "release");

const packageJson = JSON.parse(await readFile(path.join(root, "package.json"), "utf8"));
const version = String(packageJson.version);
const zipName = "locomotion-parameter-studio-" + version + ".zip";
const zipPath = path.join(releaseDir, zipName);

const required = [
  "dist-standalone/locomotion-studio.html",
  "dist/index.html",
  "README.md",
  "LICENSE",
  "THIRD_PARTY_NOTICES.md",
];
const missing = required.filter((file) => !existsSync(path.join(root, file)));
if (missing.length > 0) {
  console.error("Release needs a successful build and complete docs. Missing:");
  for (const file of missing) console.error("  - " + file);
  console.error("Run: npm run build && npm run build:standalone");
  process.exit(1);
}

// The CC0 demo packs ship with the archive. A served archive resolves them through the same
// relative path the app already uses; a single-file page can import them by hand.
const demoAssets = path.resolve(root, "..", "Demo", "Assets");
if (!existsSync(demoAssets)) {
  console.error("Release needs the CC0 demo assets. Missing: " + demoAssets);
  console.error("Run: git lfs pull");
  process.exit(1);
}

async function walk(relativeDir, output) {
  const absolute = path.join(root, relativeDir);
  const entries = await readdir(absolute, { withFileTypes: true });
  for (const entry of entries) {
    const relative = path.posix.join(relativeDir.split(path.sep).join("/"), entry.name);
    if (entry.isDirectory()) {
      await walk(relative, output);
    } else if (entry.isFile()) {
      output.push({ absolute: path.join(root, relative), name: relative });
    }
  }
}

async function walkAbsolute(absoluteDir, namePrefix, output) {
  const entries = await readdir(absoluteDir, { withFileTypes: true });
  for (const entry of entries) {
    const absolute = path.join(absoluteDir, entry.name);
    const name = namePrefix + "/" + entry.name;
    if (entry.isDirectory()) {
      await walkAbsolute(absolute, name, output);
    } else if (entry.isFile()) {
      output.push({ absolute, name });
    }
  }
}

const entries = [];
await walk("dist", entries);
// The package ships an English manual; the repository README stays the Chinese developer page.
entries.push({ absolute: path.join(root, "packaging", "README.md"), name: "README.md" });
for (const file of ["LICENSE", "THIRD_PARTY_NOTICES.md"]) {
  entries.push({ absolute: path.join(root, file), name: file });
}
// The launcher serves the extracted folder on loopback, so the bundled packs load by default.
for (const file of ["README-FIRST.txt", "Run-Studio.bat", "Serve-Studio.ps1"]) {
  entries.push({ absolute: path.join(root, "packaging", file), name: file });
}

const standalone = path.join(root, "dist-standalone", "locomotion-studio.html");
// The single-file app also sits at the archive root so extracting and double-clicking the
// obvious file works without hunting inside dist-standalone.
entries.push({ absolute: standalone, name: "dist-standalone/locomotion-studio.html" });
entries.push({ absolute: standalone, name: "locomotion-studio.html" });
await walkAbsolute(demoAssets, "Demo/Assets", entries);

// Fixed timestamp so the same inputs produce the same archive.
const DOS_TIME = 0;
const DOS_DATE = ((2026 - 1980) << 9) | (1 << 5) | 1;

const CRC_TABLE = (() => {
  const table = new Uint32Array(256);
  for (let index = 0; index < 256; index += 1) {
    let value = index;
    for (let bit = 0; bit < 8; bit += 1) {
      value = (value & 1) === 1 ? 0xedb88320 ^ (value >>> 1) : value >>> 1;
    }
    table[index] = value >>> 0;
  }
  return table;
})();

function crc32(buffer) {
  let crc = 0xffffffff;
  for (const byte of buffer) {
    crc = CRC_TABLE[(crc ^ byte) & 0xff] ^ (crc >>> 8);
  }
  return (crc ^ 0xffffffff) >>> 0;
}

const localChunks = [];
const centralChunks = [];
let offset = 0;

for (const entry of entries) {
  const name = entry.name;
  const raw = await readFile(entry.absolute);
  const nameBuffer = Buffer.from(name, "utf8");
  const deflated = deflateRawSync(raw, { level: 9 });
  const useDeflate = deflated.length < raw.length;
  const body = useDeflate ? deflated : raw;
  const crc = crc32(raw);

  const localHeader = Buffer.alloc(30);
  localHeader.writeUInt32LE(0x04034b50, 0);
  localHeader.writeUInt16LE(20, 4);
  localHeader.writeUInt16LE(0x0800, 6);
  localHeader.writeUInt16LE(useDeflate ? 8 : 0, 8);
  localHeader.writeUInt16LE(DOS_TIME, 10);
  localHeader.writeUInt16LE(DOS_DATE, 12);
  localHeader.writeUInt32LE(crc, 14);
  localHeader.writeUInt32LE(body.length, 18);
  localHeader.writeUInt32LE(raw.length, 22);
  localHeader.writeUInt16LE(nameBuffer.length, 26);
  localHeader.writeUInt16LE(0, 28);
  localChunks.push(localHeader, nameBuffer, body);

  const centralHeader = Buffer.alloc(46);
  centralHeader.writeUInt32LE(0x02014b50, 0);
  centralHeader.writeUInt16LE(20, 4);
  centralHeader.writeUInt16LE(20, 6);
  centralHeader.writeUInt16LE(0x0800, 8);
  centralHeader.writeUInt16LE(useDeflate ? 8 : 0, 10);
  centralHeader.writeUInt16LE(DOS_TIME, 12);
  centralHeader.writeUInt16LE(DOS_DATE, 14);
  centralHeader.writeUInt32LE(crc, 16);
  centralHeader.writeUInt32LE(body.length, 20);
  centralHeader.writeUInt32LE(raw.length, 24);
  centralHeader.writeUInt16LE(nameBuffer.length, 28);
  centralHeader.writeUInt16LE(0, 30);
  centralHeader.writeUInt16LE(0, 32);
  centralHeader.writeUInt16LE(0, 34);
  centralHeader.writeUInt16LE(0, 36);
  centralHeader.writeUInt32LE(0, 38);
  centralHeader.writeUInt32LE(offset, 42);
  centralChunks.push(centralHeader, nameBuffer);

  offset += localHeader.length + nameBuffer.length + body.length;
}

const centralSize = centralChunks.reduce((sum, chunk) => sum + chunk.length, 0);
const end = Buffer.alloc(22);
end.writeUInt32LE(0x06054b50, 0);
end.writeUInt16LE(0, 4);
end.writeUInt16LE(0, 6);
end.writeUInt16LE(entries.length, 8);
end.writeUInt16LE(entries.length, 10);
end.writeUInt32LE(centralSize, 12);
end.writeUInt32LE(offset, 16);
end.writeUInt16LE(0, 20);

await mkdir(releaseDir, { recursive: true });
await rm(zipPath, { force: true });
await writeFile(zipPath, Buffer.concat([...localChunks, ...centralChunks, end]));

const size = (await stat(zipPath)).size;
console.log("Release archive: release/" + zipName + " (" + (size / (1024 * 1024)).toFixed(2) + " MB)");
console.log("Contents:");
for (const entry of entries) console.log("  " + entry.name);
