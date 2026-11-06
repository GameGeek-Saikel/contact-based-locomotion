@echo off
chcp 65001 >nul
rem 先记下脚本目录：shift 会把 %0 也移走，之后再读 %~dp0 会变成参数路径。
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file lint-source-patterns.bat
rem @brief 源码模式扫描入口；规则实现是跨平台的 Build/tools/lint_source_patterns.py。
rem
rem 为什么规则不用批处理写：SourcePatterns 是 CTest，在 Ubuntu/macOS 上也要跑，而 cmd 只存在于
rem Windows。Python 3 是跨平台、且构建早已依赖的运行时（glad 生成），所以规则放在 tools/ 下，
rem 本文件只负责找解释器并把参数原样转过去。
rem
rem 用法：
rem   Build\lint-source-patterns.bat
rem   Build\lint-source-patterns.bat -Rule NoDiscardVoid
rem   Build\lint-source-patterns.bat -Allow "DemoRunner"
rem   Build\lint-source-patterns.bat -ListRules
rem
rem 参数与旧 PowerShell 版同名：-Root / -Paths / -Allow / -Rule / -IncludeSameFileOnly / -ListRules。

setlocal EnableExtensions

set "TOOL=%SCRIPT_DIR%tools\lint_source_patterns.py"
if not exist "%TOOL%" (
    echo 找不到源码模式扫描实现：%TOOL%
    exit /b 1
)

rem 解释器查找顺序：CBL_PYTHON → python → py -3。CBL_PYTHON 可能带空格，存成带引号的命令。
set "PY_CMD="
if defined CBL_PYTHON set "PY_CMD="%CBL_PYTHON%""
if not defined PY_CMD (
    where python >nul 2>&1
    if not errorlevel 1 set "PY_CMD=python"
)
if not defined PY_CMD (
    where py >nul 2>&1
    if not errorlevel 1 set "PY_CMD=py -3"
)
if not defined PY_CMD (
    echo 未找到 Python 3：源码模式扫描需要它（与 CTest 的 SourcePatterns 同一条路径）。
    echo 安装 Python 3，或用 CBL_PYTHON 指向解释器。
    exit /b 1
)

%PY_CMD% --version >nul 2>&1
if errorlevel 1 (
    echo Python 解释器无法运行：%PY_CMD%
    exit /b 1
)

%PY_CMD% "%TOOL%" %*
exit /b %ERRORLEVEL%
