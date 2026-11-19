@echo off
chcp 65001 >nul
rem Capture the script directory first: shift also consumes %0, so reading %~dp0 later returns an argument path.
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file format-check.bat
rem @brief clang-format gate: check or rewrite the repository C++ sources in place.
rem
rem The formatting baseline is clang-format from the local LLVM 23.1.2 install, shared with the clang build gate:
rem different clang-format versions lay out code differently, so the baseline must be unique.
rem
rem Usage:
rem   Build\format-check.bat
rem   Build\format-check.bat -Fix
rem   Build\format-check.bat -ClangFormat "C:\LLVM\bin\clang-format.exe" -AllowAnyVersion
rem   Build\format-check.bat -Paths "Demo,Test"

setlocal EnableExtensions EnableDelayedExpansion

set "CLANG_FORMAT="
set "FIX=0"
set "ALLOWANY=0"
set "PATHS="
set "ROOT="

:parse
if "%~1"=="" goto :parsed
if /i "%~1"=="-ClangFormat" (
    set "CLANG_FORMAT=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-Fix" (
    set "FIX=1"
    shift
    goto :parse
)
if /i "%~1"=="-AllowAnyVersion" (
    set "ALLOWANY=1"
    shift
    goto :parse
)
if /i "%~1"=="-Paths" (
    if defined PATHS (
        set "PATHS=!PATHS!,%~2"
    ) else (
        set "PATHS=%~2"
    )
    shift
    shift
    goto :parse
)
if /i "%~1"=="-Root" (
    set "ROOT=%~2"
    shift
    shift
    goto :parse
)
echo Unknown argument: %~1
echo Usage: format-check.bat [-ClangFormat PATH] [-Fix] [-AllowAnyVersion] [-Paths "Cbl,Demo"]
exit /b 2
:parsed

if defined ROOT (
    pushd "%ROOT%" >nul
) else (
    pushd "%SCRIPT_DIR%.." >nul
)
if errorlevel 1 (
    echo Cannot enter the repository root.
    exit /b 1
)
set "REPO=%CD%"

rem ===== Locate clang-format =====
if defined CLANG_FORMAT (
    if not exist "%CLANG_FORMAT%" (
        echo -ClangFormat points to a missing file: %CLANG_FORMAT%
        exit /b 1
    )
) else (
    if defined CBL_CLANG_ROOT if exist "%CBL_CLANG_ROOT%\bin\clang-format.exe" set "CLANG_FORMAT=%CBL_CLANG_ROOT%\bin\clang-format.exe"
)
if not defined CLANG_FORMAT if exist "D:\Program\LLVM\bin\clang-format.exe" set "CLANG_FORMAT=D:\Program\LLVM\bin\clang-format.exe"
if not defined CLANG_FORMAT (
    for /f "delims=" %%P in ('where clang-format 2^>nul') do if not defined CLANG_FORMAT set "CLANG_FORMAT=%%P"
)
if not defined CLANG_FORMAT (
    echo clang-format 23.1.2 not found. Install LLVM 23.1.2 and set CBL_CLANG_ROOT to its install root,
    echo or pass it explicitly with -ClangFormat.
    exit /b 1
)

set "VERSION_TEXT="
for /f "delims=" %%V in ('"!CLANG_FORMAT!" --version 2^>^&1') do if not defined VERSION_TEXT set "VERSION_TEXT=%%V"
echo clang-format: !CLANG_FORMAT!
echo Version: !VERSION_TEXT!
if "!ALLOWANY!"=="0" (
    echo !VERSION_TEXT! | findstr /C:"23.1.2" >nul
    if errorlevel 1 (
        echo clang-format version mismatch: the gate baseline is LLVM 23.1.2, found !VERSION_TEXT!.
        echo Use the clang-format shipped with LLVM 23.1.2, or pass -AllowAnyVersion to bypass this check.
        exit /b 1
    )
)

rem ===== Collect files to check =====
rem The directory list and extensions must match Build/tools/lint_source_patterns.py and the
rem format job in .github/workflows/ci.yml exactly. Keep all three in sync or local passes break in CI.
set "FILELIST=%TEMP%\cbl-format-files-%RANDOM%-%RANDOM%.txt"
type nul > "!FILELIST!"
set "FILECOUNT=0"
if defined PATHS (
    for %%P in (!PATHS!) do call :CollectDir "%%P"
) else (
    for %%P in (Cbl Animation Bridge Demo Test Benchmarks) do call :CollectDir "%%P"
)
for /f %%C in ('type "!FILELIST!" ^| find /c /v ""') do set "FILECOUNT=%%C"
if "!FILECOUNT!"=="0" (
    del "!FILELIST!" >nul 2>&1
    echo No source files found to check.
    exit /b 1
)
echo Checking !FILECOUNT! files

if "!FIX!"=="1" (
    echo Formatting in place...
    for /f "usebackq delims=" %%F in ("!FILELIST!") do (
        "!CLANG_FORMAT!" -i "%%F"
        if errorlevel 1 (
            del "!FILELIST!" >nul 2>&1
            echo clang-format failed to format in place: %%F
            popd
            exit /b 1
        )
    )
    echo Formatted in place.
)

set "VIOLATIONS=0"
set "SHOWN=0"
set "CHECKOUT=%TEMP%\cbl-format-check-%RANDOM%-%RANDOM%.txt"
for /f "usebackq delims=" %%F in ("!FILELIST!") do (
    "!CLANG_FORMAT!" --dry-run --Werror "%%F" > "!CHECKOUT!" 2>&1
    if errorlevel 1 (
        set /a VIOLATIONS+=1
        if !SHOWN! LSS 20 (
            type "!CHECKOUT!"
            set /a SHOWN+=1
        )
    )
)
del "!FILELIST!" >nul 2>&1
del "!CHECKOUT!" >nul 2>&1

if not "!VIOLATIONS!"=="0" (
    echo.
    echo !VIOLATIONS! files violate the formatting rules; showing at most 20.
    echo Run -Fix to format them in place before committing.
    popd
    exit /b 1
)

echo clang-format gate passed.
popd
exit /b 0

rem ===== Subroutine: append the source files of one directory (or a single file) to the list =====
:CollectDir
set "TARGET=%~1"
if "%TARGET%"=="" exit /b 0
if exist "%TARGET%\*" goto :collect_dir_walk
if exist "%TARGET%" (
    echo %TARGET%>>"!FILELIST!"
)
exit /b 0
:collect_dir_walk
for /r "%TARGET%" %%F in (*.h *.hpp *.cpp *.c) do echo %%F>>"!FILELIST!"
exit /b 0
