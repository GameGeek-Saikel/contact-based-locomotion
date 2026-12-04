@echo off
chcp 65001 >nul
rem Capture the script directory first: shift also consumes %0, so reading %~dp0 later returns an argument path.
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file lint-source-patterns.bat
rem @brief Entry point for the source pattern scan; the rules live in the cross-platform Build/tools/lint_source_patterns.py.
rem
rem Why the rules are not written in batch: SourcePatterns is a CTest test that also runs on Ubuntu and macOS,
rem while cmd exists only on Windows. Python 3 is cross-platform and already a build dependency (glad generation), so the rules live under tools/
rem and this file only locates an interpreter and forwards the arguments unchanged.
rem
rem Usage:
rem   Build\lint-source-patterns.bat
rem   Build\lint-source-patterns.bat -Rule NoDiscardVoid
rem   Build\lint-source-patterns.bat -Allow "LabKernel"
rem   Build\lint-source-patterns.bat -ListRules
rem
rem Argument names match the previous PowerShell version: -Root / -Paths / -Allow / -Rule / -IncludeSameFileOnly / -ListRules.

setlocal EnableExtensions

set "TOOL=%SCRIPT_DIR%tools\lint_source_patterns.py"
if not exist "%TOOL%" (
    echo Source pattern scanner not found: %TOOL%
    exit /b 1
)

rem Interpreter lookup order: CBL_PYTHON, then python, then py -3. CBL_PYTHON may contain spaces, so store it quoted.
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
    echo Python 3 not found. The source pattern scan needs it; it is the same path as the CTest SourcePatterns test.
    echo Install Python 3, or point CBL_PYTHON at an interpreter.
    exit /b 1
)

%PY_CMD% --version >nul 2>&1
if errorlevel 1 (
    echo Python interpreter does not run: %PY_CMD%
    exit /b 1
)

%PY_CMD% "%TOOL%" %*
exit /b %ERRORLEVEL%
