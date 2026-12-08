// Merged Studio tests: i18n, localization-coverage, isolation-rules.

import { afterEach, describe, expect, it } from "vitest";
import { SCOPE, i18n, setLocale, t } from "../i18n";
import { isUntitledArchiveName } from "../core/session/archive";
import { readFileSync, readdirSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import ts from "typescript";
import { checkPackageJson, checkRelativeImport, collectImportSpecifiers, findTextViolations } from "../../scripts/isolation-rules.mjs";

// ---- i18n ----
{
describe("studio localization", () => {
  afterEach(() => setLocale("en-US"));

  it("defaults to English and renders source messages", () => {
    setLocale("en-US");
    expect(i18n.getLocale()).toBe("en-US");
    expect(t("common-language")).toBe("Language");
    expect(t("common-cancel")).toBe("Cancel");
  });

  it("switches every message to the Chinese target", () => {
    setLocale("zh-CN");
    expect(i18n.getLocale()).toBe("zh-CN");
    expect(t("common-language")).toBe("语言");
    expect(t("common-cancel")).toBe("取消");
  });

  it("recognizes the untitled archive name in every locale", () => {
    expect(isUntitledArchiveName("Untitled archive")).toBe(true);
    expect(isUntitledArchiveName("未命名存档")).toBe(true);
    expect(isUntitledArchiveName("Demo")).toBe(false);
  });

  it("reports no CLIFF validation issues", () => {
    expect(i18n.validate()).toEqual([]);
  });
});
}

// ---- localization-coverage ----
{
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
}

// ---- isolation-rules ----
{
const root = "C" + ":" + "/tools/locomotion-studio";

describe("isolation rules", () => {
  it("accepts clean source", () => {
    const entry = { path: "src/a.ts", kind: "source", text: 'import { x } from "./b";\nexport const y = x;' };
    expect(findTextViolations(entry, { root })).toEqual([]);
  });

  it("rejects the parent project name", () => {
    const entry = { path: "src/a.ts", kind: "source", text: "// contact" + "-based-locomotion" };
    expect(findTextViolations(entry, { root }).length).toBeGreaterThan(0);
  });

  it("rejects Windows absolute paths", () => {
    const drive = "C" + ":" + String.fromCharCode(92) + "work" + String.fromCharCode(92) + "asset.glb";
    const entry = { path: "src/a.ts", kind: "source", text: "const p = \"" + drive + "\";" };
    expect(findTextViolations(entry, { root }).length).toBeGreaterThan(0);
  });

  it("ignores an escaped backtick after a colon", () => {
    // Minified template literals can read like `n:\``, which is not a drive path.
    const entry = { path: "src/a.ts", kind: "source", text: "const map = { n: \\`\\n\\` };" };
    expect(findTextViolations(entry, { root })).toEqual([]);
  });

  it("rejects runtime requests to absolute URLs", () => {
    const url = "https" + "://" + "example" + ".com/data.json";
    const entry = { path: "src/a.ts", kind: "source", text: "fetch(\"" + url + "\")" };
    expect(findTextViolations(entry, { root }).length).toBeGreaterThan(0);
  });

  it("rejects external hosts and CDN references", () => {
    const url = "https" + "://" + "cdn.jsdelivr" + ".net/x.png";
    const entry = { path: "src/a.css", kind: "source", text: "background: url(" + url + ")" };
    expect(findTextViolations(entry, { root }).length).toBeGreaterThan(0);
  });

  it("allows W3C namespace URLs inside documents", () => {
    const entry = { path: "README.md", kind: "doc", text: "SVG uses http://www.w3.org/2000/svg namespaces." };
    expect(findTextViolations(entry, { root })).toEqual([]);
  });

  it("rejects imports that escape the project root", () => {
    expect(checkRelativeImport("src/a.ts", "../../outside.ts", root)).not.toBeNull();
    expect(checkRelativeImport("src/a.ts", "./b.ts", root)).toBeNull();
                  });

  it("collects static and dynamic import specifiers", () => {
    const text = [
      'import { a } from "./a";',
      'import "./side-effect";',
      'const lazy = import("./lazy");',
      'export { b } from "../b";',
    ].join("\n");
    const specifiers = collectImportSpecifiers(text);
    expect(specifiers).toContain("./a");
    expect(specifiers).toContain("./side-effect");
    expect(specifiers).toContain("./lazy");
    expect(specifiers).toContain("../b");
  });

  it("rejects local and URL dependencies in package.json", () => {
    const pkg = {
      name: "tool",
      version: "1.0.0",
      dependencies: { three: "0.187.0" },
      devDependencies: { local: "file:" + "../local", remote: "https" + "://example.com/x.tgz" },
    };
    const violations = checkPackageJson(pkg);
    expect(violations.length).toBe(2);
  });
});
}
