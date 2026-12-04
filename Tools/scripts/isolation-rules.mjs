/**
 * Rules for the isolation check. Dependency-free so the check and its unit test share exactly
 * one implementation.
 */
import path from "node:path";

/**
 * Text fragments that must never appear in the tool source, config, or build output.
 *
 * `Demo/Assets` is intentionally allowed: the studio reads the optional demo UAL bundle from that
 * repository-relative directory and falls back to manual import when it is absent.
 */
export const FORBIDDEN_TOKENS = [
  "contact-based-locomotion",
  "contact_based_locomotion",
  "Demo/Kit",
  "Demo\\Kit",
  "Cbl/Core",
  "Cbl\\Core",
  "CMakePresets.json",
];

/** Hosts that must not appear anywhere, including the built bundles. */
export const FORBIDDEN_HOSTS = [
  "cdn.jsdelivr.net",
  "cdnjs.cloudflare.com",
  "unpkg.com",
  "fonts.googleapis.com",
  "fonts.gstatic.com",
  "raw.githubusercontent.com",
  "threejs.org/build",
  "esm.sh",
];

/** Absolute URL prefixes that are allowed because they are identifiers, not requests. */
export const ALLOWED_URL_PREFIXES = [
  "http://www.w3.org/",
  "https://www.w3.org/",
  "http://schemas.xmlsoap.org/",
  "http://127.0.0.1",
  "http://localhost",
];

/** Local path dependency prefixes rejected in package.json. */
export const FORBIDDEN_DEPENDENCY_PREFIXES = ["file:", "link:", "../", "./", "http://", "https://"];

// Require a path character after the separator. A bundled template literal can read like `n:\``
// (an escaped backtick), which is not a drive path.
const ABSOLUTE_WINDOWS = /(?:^|[^A-Za-z0-9])[A-Za-z]:[\\/][A-Za-z0-9_.$~-]/;
const ABSOLUTE_POSIX = /(^|[^A-Za-z0-9])\/(?:Users|home|mnt|Volumes)\/[A-Za-z0-9_.-]+\//;
const FILE_URL = /file:\/\//;
const QUOTE_CHARS = "\x22\x27\x60";

/**
 * Find violations in one text blob.
 * @param {{ path: string, text: string, kind: string }} entry
 * @param {{ root: string }} options
 * @returns {string[]} violations as human readable strings
 */
export function findTextViolations(entry, options) {
  const violations = [];
  const isDocument = entry.kind === "doc";
  for (const token of FORBIDDEN_TOKENS) {
    if (entry.text.includes(token)) {
      violations.push(entry.path + ": contains forbidden project fragment " + JSON.stringify(token));
    }
  }
  for (const host of FORBIDDEN_HOSTS) {
    if (entry.text.includes(host)) {
      violations.push(entry.path + ": references external host " + host);
    }
  }
  if (ABSOLUTE_WINDOWS.test(entry.text)) {
    violations.push(entry.path + ": contains a Windows absolute path");
  }
  if (ABSOLUTE_POSIX.test(entry.text)) {
    violations.push(entry.path + ": contains a POSIX absolute path");
  }
  if (!isDocument && FILE_URL.test(entry.text)) {
    violations.push(entry.path + ": contains a file:// reference");
  }
  const networkPatterns = [
    /\bfetch\s*\(\s*[^\w\s]?https?:/g,
    /\bnew\s+URL\s*\(\s*[^\w\s]?https?:/g,
    /\bimport\s*\(\s*[^\w\s]?https?:/g,
    /\bXMLHttpRequest\b[\s\S]{0,120}?open\s*\(\s*[^)]{0,40}?https?:/g,
  ];
  for (const pattern of networkPatterns) {
    pattern.lastIndex = 0;
    if (pattern.test(entry.text)) {
      violations.push(entry.path + ": performs a runtime request to an absolute URL");
    }
  }
  // Source files must not cite absolute URLs at all; docs may cite references; minified vendor
  // bundles (three, react) contain URLs in warning strings and schema identifiers. For bundles
  // only request-capable shapes are violations, so a string constant is not flagged.
  if (entry.kind === "source" || entry.kind === "config") {
    const urlPattern = /https?:\/\/[^\s"'\x60)\]},;]+/g;
    let match;
    while ((match = urlPattern.exec(entry.text)) !== null) {
      const url = match[0];
      if (!ALLOWED_URL_PREFIXES.some((prefix) => url.startsWith(prefix))) {
        violations.push(entry.path + ": contains absolute URL " + url);
      }
    }
  }
  if (entry.kind === "build") {
    const requestPatterns = [
      /\bfetch\s*\(\s*["'\x60]https?:/g,
      /\bnew\s+URL\s*\(\s*["'\x60]https?:/g,
      /\bimport\s*\(\s*["'\x60]https?:/g,
      /\b(?:src|href)\s*=\s*["']https?:/g,
      /url\(\s*["']?https?:/g,
      /@import\s+["']https?:/g,
    ];
    for (const pattern of requestPatterns) {
      pattern.lastIndex = 0;
      if (pattern.test(entry.text)) {
        violations.push(entry.path + ": build output requests an absolute URL (" + pattern.source + ")");
      }
    }
  }
  return violations;
}

/**
 * Resolve a relative import and report whether it escapes the project root.
 * @param {string} filePath path of the importing file, relative to root
 * @param {string} specifier the import specifier
 * @param {string} root absolute project root
 * @returns {string | null} a violation message, or null when the import stays inside root
 */
export function checkRelativeImport(filePath, specifier, root) {
  if (!specifier.startsWith(".")) return null;
  const importer = path.resolve(root, filePath);
  const target = path.resolve(path.dirname(importer), specifier);
  const normalizedRoot = path.resolve(root) + path.sep;
  if (target !== path.resolve(root) && !target.startsWith(normalizedRoot)) {
    return filePath + ": import " + JSON.stringify(specifier) + " escapes the project root";
  }
  return null;
}

/**
 * Scan import specifiers in a source text.
 * @param {string} text
 * @returns {string[]} specifiers
 */
export function collectImportSpecifiers(text) {
  const specifiers = [];
  const patterns = [
    /(?:^|\n)\s*(?:import|export)\s+(?:[\s\S]*?)\s+from\s+["']([^"']+)["']/g,
    /(?:^|\n)\s*import\s+["']([^"']+)["']/g,
    /\bimport\s*\(\s*["']([^"']+)["']\s*\)/g,
  ];
  for (const pattern of patterns) {
    let match;
    while ((match = pattern.exec(text)) !== null) {
      const specifier = match[1];
      if (specifier !== undefined) specifiers.push(specifier);
    }
  }
  return specifiers;
}

/** Validate the package.json dependency blocks. */
export function checkPackageJson(pkg) {
  const violations = [];
  const blocks = ["dependencies", "devDependencies", "optionalDependencies", "peerDependencies"];
  for (const block of blocks) {
    const entries = pkg[block];
    if (entries === undefined) continue;
    for (const [name, version] of Object.entries(entries)) {
      if (typeof version !== "string") {
        violations.push("package.json: " + block + "." + name + " is not a version string");
        continue;
      }
      if (FORBIDDEN_DEPENDENCY_PREFIXES.some((prefix) => version.startsWith(prefix))) {
        violations.push("package.json: " + block + "." + name + " uses a local or URL dependency: " + version);
      }
    }
  }
  if (pkg.name === undefined || pkg.version === undefined) {
    violations.push("package.json: name and version are required");
  }
  return violations;
}
