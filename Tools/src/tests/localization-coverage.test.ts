import { readdirSync, readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import ts from "typescript";
import { describe, expect, it } from "vitest";
import { SCOPE, i18n } from "../i18n";

const SRC = fileURLToPath(new URL("..", import.meta.url));
const HAN = /\p{Script=Han}/u;
const SKIP_DIRS = new Set(["tests", "locales", "i18n"]);

function sourceFiles(dir: string, output: string[] = []): string[] {
  for (const entry of readdirSync(dir, { withFileTypes: true })) {
    const full = path.join(dir, entry.name);
    if (entry.isDirectory()) {
      if (!SKIP_DIRS.has(entry.name)) sourceFiles(full, output);
      continue;
    }
    if (entry.isFile() && /\.(ts|tsx)$/.test(entry.name) && !entry.name.endsWith(".d.ts")) output.push(full);
  }
  return output;
}

/** Every Chinese fragment that survives in a string or JSX text node. */
function chineseFragments(file: string): string[] {
  const text = readFileSync(file, "utf8");
  const kind = file.endsWith(".tsx") ? ts.ScriptKind.TSX : ts.ScriptKind.TS;
  const source = ts.createSourceFile(file, text, ts.ScriptTarget.Latest, true, kind);
  const found: string[] = [];
  const record = (value: string): void => {
    if (HAN.test(value)) found.push(value.replace(/\s+/g, " ").trim());
  };
  const visit = (node: ts.Node): void => {
    if (ts.isStringLiteral(node) || ts.isNoSubstitutionTemplateLiteral(node)) record(node.text);
    else if (ts.isJsxText(node)) record(node.text);
    else if (ts.isTemplateExpression(node)) {
      record(node.head.text);
      for (const span of node.templateSpans) record(span.literal.text);
    }
    ts.forEachChild(node, visit);
  };
  visit(source);
  return found;
}

describe("localization coverage", () => {
  it("has no raw Chinese text outside the locale resources", () => {
    const offenders: string[] = [];
    for (const file of sourceFiles(SRC)) {
      for (const fragment of chineseFragments(file)) {
        offenders.push(path.relative(SRC, file) + ": " + fragment);
      }
    }
    expect(offenders).toEqual([]);
  });

  it("defines every t() key in both locales", () => {
    const keys = new Set<string>();
    const pattern = /\bt\(\s*["\']([a-z0-9][a-z0-9.-]*)["\']/g;
    for (const file of sourceFiles(SRC)) {
      const text = readFileSync(file, "utf8");
      for (const match of text.matchAll(pattern)) {
        const key = match[1];
        // A key assembled at runtime, such as `t("check-" + slug)`, is not a literal key.
        if (key !== undefined && !key.endsWith("-") && !key.endsWith(".")) keys.add(key);
      }
    }
    const english = new Set(i18n.query({ locale: "en-US" }).map((record) => record.id));
    const chinese = new Set(i18n.query({ locale: "zh-CN" }).map((record) => record.id));
    const missingEnglish = [...keys].filter((key) => !english.has(key));
    const missingChinese = [...keys].filter((key) => !chinese.has(key));
    expect(missingEnglish).toEqual([]);
    expect(missingChinese).toEqual([]);
  });

  it("keeps the English source identical in both locale documents", () => {
    const english = new Map(
      i18n.query({ locale: "en-US" }).map((record) => [record.id, record.source]),
    );
    const chinese = new Map(
      i18n.query({ locale: "zh-CN" }).map((record) => [record.id, record.source]),
    );
    const mismatches = [...english]
      .filter(([id, source]) => chinese.get(id) !== source)
      .map(([id]) => id);
    expect(mismatches).toEqual([]);
  });

  it("has the same entry IDs in English and Chinese", () => {
    const english = new Set(i18n.query({ locale: "en-US" }).map((record) => record.id));
    const chinese = new Set(i18n.query({ locale: "zh-CN" }).map((record) => record.id));
    expect([...english].filter((id) => !chinese.has(id))).toEqual([]);
    expect([...chinese].filter((id) => !english.has(id))).toEqual([]);
  });

  it("resolves a sample key through the shared scope", () => {
    expect(i18n.has("app-title", SCOPE)).toBe(true);
  });
});
