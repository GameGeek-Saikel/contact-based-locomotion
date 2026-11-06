#!/usr/bin/env python3
# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
r"""源码模式扫描：把「MSVC 过、GCC/clang 才报」的静态盲区前移成一份可扩展的规则清单。

本地已有 clang 编译门禁（Build/build-clang.bat），CI 还在三个系统上跑 GCC/clang，但仍有一类
问题只在源码形态上可判，且反复出现「本地全绿、CI 红」。本脚本把这些编译器特定但可静态判定的
模式集中成规则清单，本地与 CI 用同一份判据。

规则清单（每条规则都支持行内豁免注释与 -Allow 正则白名单）：

1. NoDiscardVoid  [[nodiscard]] 应用于 void 返回类型。
   依据：GCC 的 -Werror=attributes 与 clang 的 -Werror,-Wignored-attributes 都直接报错，
   而 MSVC 只给一条可能被忽略的提示。判定会跳过 [[...]] 之后的 inline/static/constexpr 等
   说明符，并区分 void、void\* 与 void (\*)()。
2. DeadConstants  定义了但全树从未使用的 constexpr 常量。
   依据：GCC/clang 的 -Wunused-const-variable，本脚本接管该规则并保留其
   -IncludeSameFileOnly 严格模式。

只报不删；命中任何违规以退出码 1 结束。

参数（PowerShell 与 Python 两种拼写都接受，例如 -Root 与 --root）：
    -Root PATH               仓库根目录；默认取脚本所在目录的上两级（Build/tools 的上一级）。
    -Paths A B ...           相对根目录的扫描目录，默认 Cbl、Animation、Bridge、Demo、Test、Benchmarks。
                             这份目录清单与扩展名必须与 Build/format-check.bat 和
                             .github/workflows/ci.yml 的 format 作业逐字一致，三处任一改动都要同步。
    -Allow REGEX ...         正则白名单，按「相对路径:行号:消息」匹配，命中即跳过。
    -Rule NAME ...           只跑指定规则名；默认跑全部。
    -IncludeSameFileOnly     DeadConstants 严格模式：把「只在本文件之外使用」的常量也判为违规。
    -ListRules               列出规则清单后退出。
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
        "[[nodiscard]] 应用于 void 返回类型（GCC -Werror=attributes / clang -Wignored-attributes）",
    ),
    (
        "DeadConstants",
        "定义了但全树从未使用的 constexpr 常量（GCC/clang -Wunused-const-variable）",
    ),
)

DEFAULT_PATHS = ("Cbl", "Animation", "Bridge", "Demo", "Test", "Benchmarks")
EXTENSIONS = frozenset({".h", ".hpp", ".cpp", ".c"})

# 说明符判定与 PowerShell 版一致：必须后接非标识符字符才算说明符。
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
# 与旧 PowerShell 版同一条正则；它是大小写敏感的（说明符只认小写）。
DEFINITION_PATTERN = re.compile(
    r"^\s*(?:(?:inline|static)\s+)*constexpr\s+[A-Za-z_][\w:<>,\s\*&]*?\s+([A-Za-z_]\w*)\s*[\{=]"
)
COMMENT_LINE_PATTERN = re.compile(r"^\s*(//|\*|/\*)")
LINE_SPLIT_PATTERN = re.compile(r"\r?\n")
ALLOW_MARKER = "CBL-ALLOW:"
# 与 PowerShell 版的 \b名称\b 等价：只统计完整标识符。一次分词后按名称查表，
# 避免「每个常量 × 每个文件」各跑一次正则（本仓库约 545 × 228 次，实测 30 s）。
IDENTIFIER_PATTERN = re.compile(r"(?<!\w)[A-Za-z_]\w*")


def strip_comments(text: str) -> str:
    """把注释替换成空格、保留换行与字符串字面量，长度与行结构不变，便于按偏移定位行号。"""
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
    """行首偏移表 + 二分查找：把字符偏移换成 1 基行号。"""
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
    """规则 1：[[nodiscard]] 后的第一个返回类型是 void。

    返回 (起始偏移, 名称结束偏移, 消息)。判定顺序与 PowerShell 版一致：先跳过后续属性
    [[...]]，再跳过声明说明符，最后看 void；void 后必须是非标识符字符，再读函数名。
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
                                (match.start(), end, f"[[nodiscard]] 应用于 void 返回类型 '{code[name:end]}'")
                            )
            break
    return results


def test_inline_exempt(raw: str, starts: list[int], lines: list[str], start_index: int, end_index: int) -> bool:
    """命中跨过的行里出现 CBL-ALLOW: 即豁免（与 PowerShell 版一样大小写不敏感）。"""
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
    # newline="" 保留原始换行：注释剥离与行号映射都按字节位置推导。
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
        description="源码模式扫描：[[nodiscard]] void 与未使用的 constexpr 常量。",
    )
    parser.add_argument("-Root", "--root", default=root_default, metavar="PATH", help="仓库根目录")
    parser.add_argument(
        "-Paths",
        "--paths",
        nargs="+",
        action="append",
        default=None,
        metavar="PATH",
        help="相对根目录的扫描目录",
    )
    parser.add_argument(
        "-Allow",
        "--allow",
        nargs="+",
        action="append",
        default=None,
        metavar="REGEX",
        help="按「相对路径:行号:消息」匹配的正则白名单",
    )
    parser.add_argument(
        "-Rule", "--rule", nargs="+", action="append", default=None, metavar="NAME", help="只跑指定规则"
    )
    parser.add_argument(
        "-IncludeSameFileOnly",
        "--include-same-file-only",
        action="store_true",
        help="DeadConstants 严格模式",
    )
    parser.add_argument("-ListRules", "--list-rules", action="store_true", help="列出规则清单后退出")
    return parser


def configure_output() -> None:
    """CI 会把输出重定向成管道；Windows runner 的默认代码页不是 UTF-8，中文会直接抛编码错误。

    控制台上 Python 走 WriteConsoleW，重配成 UTF-8 不会破坏中文显示；管道里则统一成 UTF-8，
    让 CI 日志按同一编码读取。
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
        print(f"仓库根目录不存在：{arguments.root}", file=sys.stderr)
        return 1

    requested_rules = flatten(arguments.rule)
    selected_rules = [
        name
        for name, _ in RULES
        if not requested_rules or any(name.lower() == item.lower() for item in requested_rules)
    ]
    if not selected_rules:
        print(f"没有匹配的规则：{', '.join(requested_rules)}。用 -ListRules 查看可用规则。", file=sys.stderr)
        return 1

    try:
        allow_patterns = [re.compile(pattern, re.IGNORECASE) for pattern in flatten(arguments.allow)]
    except re.error as error:
        print(f"-Allow 正则无效：{error}", file=sys.stderr)
        return 1

    files = collect_files(root, flatten(arguments.paths, DEFAULT_PATHS))
    if not files:
        print(f"没有找到需要扫描的源文件：{root}", file=sys.stderr)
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
            print(f"无法读取源文件：{file}（{error}）", file=sys.stderr)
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
                message = f"未使用常量 '{name}'"
                if test_allowed(allow_patterns, relative, line, message):
                    exempt[rule_name] += 1
                    continue
                hits[rule_name].append(f"{relative}:{line}: {message}")
                continue

            same_count = identifier_counts[file].get(name, 0)
            if same_count <= 1:
                message = f"同文件未使用（全树 {tree_count} 次）'{name}'"
                if test_allowed(allow_patterns, relative, line, message):
                    exempt[rule_name] += 1
                    continue
                if arguments.include_same_file_only:
                    hits[rule_name].append(f"{relative}:{line}: {message}")
                else:
                    informational.append(f"{relative}:{line}: {message}")

    total_hits = 0
    print(f"源码模式扫描：{len(files)} 个文件、{len(selected_rules)} 条规则。")
    for rule_name in selected_rules:
        hit_count = len(hits[rule_name])
        total_hits += hit_count
        print(f"  [{rule_name}] 命中 {hit_count}、豁免 {exempt[rule_name]}")

    if informational:
        print("同文件未使用但被其它文件引用的公共契约常量（默认不判失败；-IncludeSameFileOnly 可改为失败）：")
        for item in informational:
            print(f"  {item}")

    if total_hits > 0:
        print(f"发现 {total_hits} 条源码模式违规：")
        for rule_name in selected_rules:
            for hit in hits[rule_name]:
                print(f"  [{rule_name}] {hit}")
        return 1

    print("源码模式扫描通过。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
