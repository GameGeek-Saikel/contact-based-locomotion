import { describe, expect, it } from "vitest";
import {
  checkPackageJson,
  checkRelativeImport,
  collectImportSpecifiers,
  findTextViolations,
} from "../../scripts/isolation-rules.mjs";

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