#!/usr/bin/env python3
# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
r"""Source pattern scan: turn static blind spots that pass MSVC but fail GCC/clang into an extensible rule set.

The local clang build gate (Build/build-clang.bat) exists and CI runs GCC/clang on three systems, yet
one class of problem can be judged only from source shape, and it keeps appearing as green locally and
red in CI. This script collects these compiler-specific but statically checkable patterns into one rule
set shared by local runs and CI.

Rules (each supports an inline exemption comment and the -Allow regular expression allowlist):

1. NoDiscardVoid  [[nodiscard]] applied to a void return type.
   Rationale: GCC -Werror=attributes and clang -Werror,-Wignored-attributes both fail the build, while
   MSVC only emits a warning that is easy to ignore. The check skips inline/static/constexpr specifiers
   after [[...]] and distinguishes void, void\* and void (\*)().
2. DeadConstants  constexpr constants defined but never used anywhere in the tree.
   Rationale: GCC/clang -Wunused-const-variable. This script takes over that rule and keeps its
   -IncludeSameFileOnly strict mode.

Reports only, never deletes. Exits with code 1 on any violation.

Arguments (both PowerShell and Python spellings are accepted, for example -Root and --root):
    -Root PATH               Repository root. Defaults to the two levels above this script (the parent of Build/tools).
    -Paths A B ...           Directories to scan, relative to the root. Defaults to Cbl, Animation, Bridge, Demo, Test, Benchmarks.
                             This directory list and the extensions must match Build/format-check.bat and the
                             format job in .github/workflows/ci.yml exactly. Keep all three in sync.
    -Allow REGEX ...         Regular expression allowlist matched against "relative/path:line: message"; a match is skipped.
    -Rule NAME ...           Run only the named rules. Defaults to all rules.
    -IncludeSameFileOnly     DeadConstants strict mode: also flag constants used only outside their own file.
    -ListRules               List the rules and exit.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from collections import Counter
from pathlib import Path

RULES = (
    (
        "NoDiscardVoid",
        "[[nodiscard]] applied to a void return type (GCC -Werror=attributes / clang -Wignored-attributes)",
    ),
    (
        "DeadConstants",
        "constexpr constant defined but never used anywhere in the tree (GCC/clang -Wunused-const-variable)",
    ),
)

DEFAULT_PATHS = ("Cbl", "Animation", "Bridge", "Demo", "Test", "Benchmarks")
EXTENSIONS = frozenset({".h", ".hpp", ".cpp", ".c"})

# The specifier check matches the PowerShell version: it counts only when followed by a non-identifier character.
DECLARATION_SPECIFIERS = (
    "inline",
    "static",
    "constexpr",
    "consteval",
    "constinit",
    "extern",
    "virtual",
    "friend",
    "explicit",
)

NODISCARD_PATTERN = re.compile(r"\[\[\s*nodiscard\s*\]\]")
# Same regular expression as the previous PowerShell version; it is case-sensitive and matches only lowercase specifiers.
DEFINITION_PATTERN = re.compile(
    r"^\s*(?:(?:inline|static)\s+)*constexpr\s+[A-Za-z_][\w:<>,\s\*&]*?\s+([A-Za-z_]\w*)\s*[\{=]"
)
COMMENT_LINE_PATTERN = re.compile(r"^\s*(//|\*|/\*)")
LINE_SPLIT_PATTERN = re.compile(r"\r?\n")
ALLOW_MARKER = "CBL-ALLOW:"
# Equivalent to \bname\b in the PowerShell version: only whole identifiers are counted. Tokenize once
# and look names up in a table instead of running a regular expression per constant per file.
IDENTIFIER_PATTERN = re.compile(r"(?<!\w)[A-Za-z_]\w*")


def strip_comments(text: str) -> str:
    """Replace comments with spaces, keep newlines and string literals, and preserve length and line structure for offset-based line lookup."""
    chars = list(text)
    length = len(chars)
    state = "normal"
    index = 0
    while index < length:
        char = chars[index]
        if state == "normal":
            if char == "/" and index + 1 < length:
                following = chars[index + 1]
                if following == "/":
                    chars[index] = " "
                    chars[index + 1] = " "
                    index += 2
                    state = "line"
                    continue
                if following == "*":
                    chars[index] = " "
                    chars[index + 1] = " "
                    index += 2
                    state = "block"
                    continue
            if char == '"':
                state = "double"
                index += 1
                continue
            if char == "'":
                state = "single"
                index += 1
                continue
            index += 1
            continue
        if state == "line":
            if char == "\n":
                state = "normal"
                index += 1
                continue
            chars[index] = " "
            index += 1
            continue
        if state == "block":
            if char == "*" and index + 1 < length and chars[index + 1] == "/":
                chars[index] = " "
                chars[index + 1] = " "
                index += 2
                state = "normal"
                continue
            if char != "\n":
                chars[index] = " "
            index += 1
            continue
        if state == "double":
            if char == "\\" and index + 1 < length:
                index += 2
                continue
            if char == '"':
                state = "normal"
            index += 1
            continue
        if char == "\\" and index + 1 < length:
            index += 2
            continue
        if char == "'":
            state = "normal"
        index += 1
    return "".join(chars)


def get_line_starts(text: str) -> list[int]:
    starts = [0]
    for index, char in enumerate(text):
        if char == "\n":
            starts.append(index + 1)
    return starts


def line_of_index(starts: list[int], index: int) -> int:
    """Line-start offset table plus binary search: convert a character offset to a 1-based line number."""
    low = 0
    high = len(starts) - 1
    while low < high:
        middle = (low + high + 1) // 2
        if starts[middle] <= index:
            low = middle
        else:
            high = middle - 1
    return low + 1


def is_identifier_char(char: str) -> bool:
    return char.isalnum() or char == "_"


def find_nodiscard_void(code: str) -> list[tuple[int, int, str]]:
    """Rule 1: the first return type after [[nodiscard]] is void.

    Returns (start offset, name end offset, message). The order matches the previous PowerShell
    version: skip trailing [[...]] attributes, skip declaration specifiers, then check void. A
    non-identifier character must follow void, and the function name is read after it.
    """
    results: list[tuple[int, int, str]] = []
    length = len(code)
    for match in NODISCARD_PATTERN.finditer(code):
        index = match.end()
        guard = 0
        while index < length and guard < 64:
            guard += 1
            while index < length and code[index].isspace():
                index += 1
            if index >= length:
                break
            if code.startswith("[[", index):
                close = code.find("]]", index)
                if close < 0:
                    break
                index = close + 2
                continue
            skipped = False
            for specifier in DECLARATION_SPECIFIERS:
                if code.startswith(specifier, index):
                    after = index + len(specifier)
                    if after >= length or not is_identifier_char(code[after]):
                        index = after
                        skipped = True
                        break
            if skipped:
                continue
            if code.startswith("void", index):
                after = index + 4
                if after >= length or not is_identifier_char(code[after]):
                    name = after
                    while name < length and code[name].isspace():
                        name += 1
                    if name < length:
                        first = code[name]
                        if first.isalpha() or first in "_~":
                            end = name
                            while end < length and (code[end].isalnum() or code[end] in "_~"):
                                end += 1
                            results.append(
                                (match.start(), end, f"[[nodiscard]] applied to void return type '{code[name:end]}'")
                            )
            break
    return results


def test_inline_exempt(raw: str, starts: list[int], lines: list[str], start_index: int, end_index: int) -> bool:
    """Exempt when any line spanned by the hit contains CBL-ALLOW: (case-insensitive, as before)."""
    first_line = line_of_index(starts, start_index)
    last_line = line_of_index(starts, end_index)
    for line_number in range(first_line, min(last_line, len(lines)) + 1):
        if ALLOW_MARKER.lower() in lines[line_number - 1].lower():
            return True
    return False


def test_allowed(patterns: list[re.Pattern[str]], relative: str, line: int, message: str) -> bool:
    subject = f"{relative}:{line}: {message}"
    return any(pattern.search(subject) for pattern in patterns)


def collect_files(root: Path, scan_paths: list[str]) -> list[Path]:
    files: list[Path] = []
    seen: set[str] = set()
    for scan_path in scan_paths:
        candidate = Path(scan_path)
        full = candidate if candidate.is_absolute() else root / candidate
        if not full.exists():
            continue
        for file in sorted(full.rglob("*")):
            if not file.is_file() or file.suffix.lower() not in EXTENSIONS:
                continue
            key = str(file).lower()
            if key in seen:
                continue
            seen.add(key)
            files.append(file)
    return files


def read_source(path: Path) -> str:
    # newline="" preserves original line endings: comment stripping and line mapping work from byte offsets.
    with open(path, "r", encoding="utf-8-sig", newline="") as handle:
        return handle.read()


def relative_path(root: Path, file: Path) -> str:
    try:
        return os.path.relpath(file, root)
    except ValueError:
        return str(file)


def flatten(values: list[list[str]] | None, default: tuple[str, ...] = ()) -> list[str]:
    if not values:
        return list(default)
    return [item for group in values for item in group]


def build_parser() -> argparse.ArgumentParser:
    root_default = str(Path(__file__).resolve().parents[2])
    parser = argparse.ArgumentParser(
        add_help=True,
        description="Source pattern scan for [[nodiscard]] void and unused constexpr constants.",
    )
    parser.add_argument("-Root", "--root", default=root_default, metavar="PATH", help="repository root")
    parser.add_argument(
        "-Paths",
        "--paths",
        nargs="+",
        action="append",
        default=None,
        metavar="PATH",
        help="directories to scan, relative to the root",
    )
    parser.add_argument(
        "-Allow",
        "--allow",
        nargs="+",
        action="append",
        default=None,
        metavar="REGEX",
        help="regular expression allowlist matched against 'relative/path:line: message'",
    )
    parser.add_argument(
        "-Rule", "--rule", nargs="+", action="append", default=None, metavar="NAME", help="run only the named rules"
    )
    parser.add_argument(
        "-IncludeSameFileOnly",
        "--include-same-file-only",
        action="store_true",
        help="DeadConstants strict mode",
    )
    parser.add_argument("-ListRules", "--list-rules", action="store_true", help="list the rules and exit")
    return parser


def configure_output() -> None:
    """CI redirects output to a pipe, and the default Windows runner code page is not UTF-8, so
    non-ASCII text raises encoding errors.

    On a console Python writes through WriteConsoleW, so reconfiguring to UTF-8 keeps text readable;
    pipes get one UTF-8 encoding so CI logs are read back consistently.
    """
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except (AttributeError, ValueError):
            pass


def main(argv: list[str] | None = None) -> int:
    configure_output()
    arguments = build_parser().parse_args(argv)

    if arguments.list_rules:
        for name, description in RULES:
            print(f"{name}: {description}")
        return 0

    root = Path(arguments.root).resolve()
    if not root.is_dir():
        print(f"Repository root does not exist: {arguments.root}", file=sys.stderr)
        return 1

    requested_rules = flatten(arguments.rule)
    selected_rules = [
        name
        for name, _ in RULES
        if not requested_rules or any(name.lower() == item.lower() for item in requested_rules)
    ]
    if not selected_rules:
        print(f"No matching rule: {', '.join(requested_rules)}. Use -ListRules to list available rules.", file=sys.stderr)
        return 1

    try:
        allow_patterns = [re.compile(pattern, re.IGNORECASE) for pattern in flatten(arguments.allow)]
    except re.error as error:
        print(f"Invalid -Allow regular expression: {error}", file=sys.stderr)
        return 1

    files = collect_files(root, flatten(arguments.paths, DEFAULT_PATHS))
    if not files:
        print(f"No source files found to scan: {root}", file=sys.stderr)
        return 1

    raw_contents: dict[Path, str] = {}
    code_contents: dict[Path, str] = {}
    line_starts: dict[Path, list[int]] = {}
    line_lists: dict[Path, list[str]] = {}
    identifier_counts: dict[Path, Counter[str]] = {}
    overall_counts: Counter[str] = Counter()
    for file in files:
        try:
            text = read_source(file)
        except (OSError, UnicodeDecodeError) as error:
            print(f"Cannot read source file: {file} ({error})", file=sys.stderr)
            return 1
        raw_contents[file] = text
        code_contents[file] = strip_comments(text)
        line_starts[file] = get_line_starts(text)
        line_lists[file] = LINE_SPLIT_PATTERN.split(text)
        counts = Counter(IDENTIFIER_PATTERN.findall(text))
        identifier_counts[file] = counts
        overall_counts.update(counts)

    hits: dict[str, list[str]] = {name: [] for name in selected_rules}
    exempt: dict[str, int] = {name: 0 for name in selected_rules}
    informational: list[str] = []

    if "NoDiscardVoid" in selected_rules:
        rule_name = "NoDiscardVoid"
        for file in files:
            relative = relative_path(root, file)
            for start, end, message in find_nodiscard_void(code_contents[file]):
                line = line_of_index(line_starts[file], start)
                if test_inline_exempt(raw_contents[file], line_starts[file], line_lists[file], start, end) or (
                    test_allowed(allow_patterns, relative, line, message)
                ):
                    exempt[rule_name] += 1
                    continue
                hits[rule_name].append(f"{relative}:{line}: {message}")

    if "DeadConstants" in selected_rules:
        rule_name = "DeadConstants"
        definitions: list[tuple[Path, int, str]] = []
        for file in files:
            for index, line in enumerate(line_lists[file]):
                if "constexpr" not in line.lower():
                    continue
                if ALLOW_MARKER.lower() in line.lower():
                    continue
                if COMMENT_LINE_PATTERN.match(line):
                    continue
                match = DEFINITION_PATTERN.match(line)
                if match is None:
                    continue
                definitions.append((file, index + 1, match.group(1)))

        for file, line, name in definitions:
            relative = relative_path(root, file)
            tree_count = overall_counts.get(name, 0)
            if tree_count <= 1:
                message = f"unused constant '{name}'"
                if test_allowed(allow_patterns, relative, line, message):
                    exempt[rule_name] += 1
                    continue
                hits[rule_name].append(f"{relative}:{line}: {message}")
                continue

            same_count = identifier_counts[file].get(name, 0)
            if same_count <= 1:
                message = f"unused in this file (used {tree_count} times tree-wide) '{name}'"
                if test_allowed(allow_patterns, relative, line, message):
                    exempt[rule_name] += 1
                    continue
                if arguments.include_same_file_only:
                    hits[rule_name].append(f"{relative}:{line}: {message}")
                else:
                    informational.append(f"{relative}:{line}: {message}")

    total_hits = 0
    print(f"Source pattern scan: {len(files)} files, {len(selected_rules)} rules.")
    for rule_name in selected_rules:
        hit_count = len(hits[rule_name])
        total_hits += hit_count
        print(f"  [{rule_name}] {hit_count} hits, {exempt[rule_name]} exempt")

    if informational:
        print("Constants used by other files but not their own (not a failure by default; -IncludeSameFileOnly makes it one):")
        for item in informational:
            print(f"  {item}")

    if total_hits > 0:
        print(f"Found {total_hits} source pattern violations:")
        for rule_name in selected_rules:
            for hit in hits[rule_name]:
                print(f"  [{rule_name}] {hit}")
        return 1

    print("Source pattern scan passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
