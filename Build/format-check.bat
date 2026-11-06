@echo off
chcp 65001 >nul
rem 先记下脚本目录：shift 会把 %0 也移走，之后再读 %~dp0 会变成参数路径。
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file format-check.bat
rem @brief clang-format 门禁：检查或就地格式化仓库 C++ 源码。
rem
rem 格式化基准固定为本机 LLVM 23.1.2 的 clang-format，与 clang 编译门禁共用同一套 LLVM：
rem 不同 clang-format 版本给出不同排版，基准必须唯一。
rem
rem 用法：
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
echo 未知参数：%~1
echo 用法：format-check.bat [-ClangFormat PATH] [-Fix] [-AllowAnyVersion] [-Paths "Cbl,Demo"]
exit /b 2
:parsed

if defined ROOT (
    pushd "%ROOT%" >nul
) else (
    pushd "%SCRIPT_DIR%.." >nul
)
if errorlevel 1 (
    echo 无法进入仓库根目录。
    exit /b 1
)
set "REPO=%CD%"

rem ===== 定位 clang-format =====
if defined CLANG_FORMAT (
    if not exist "%CLANG_FORMAT%" (
        echo -ClangFormat 指向的文件不存在：%CLANG_FORMAT%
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
    echo 未找到 clang-format 23.1.2。请安装 LLVM 23.1.2，把安装根目录设为 CBL_CLANG_ROOT，
    echo 或用 -ClangFormat 显式指定。
    exit /b 1
)

set "VERSION_TEXT="
for /f "delims=" %%V in ('"!CLANG_FORMAT!" --version 2^>^&1') do if not defined VERSION_TEXT set "VERSION_TEXT=%%V"
echo clang-format: !CLANG_FORMAT!
echo 版本: !VERSION_TEXT!
if "!ALLOWANY!"=="0" (
    echo !VERSION_TEXT! | findstr /C:"23.1.2" >nul
    if errorlevel 1 (
        echo clang-format 版本不匹配：门禁基准是 LLVM 23.1.2，当前是 !VERSION_TEXT!。
        echo 请改用 LLVM 23.1.2 自带的 clang-format，或用 -AllowAnyVersion 临时绕过。
        exit /b 1
    )
)

rem ===== 收集受检文件 =====
rem 目录清单与扩展名必须与 Build/tools/lint_source_patterns.py 和 .github/workflows/ci.yml 的
rem format 作业逐字一致，三处任一改动都要同步，否则会出现「本地过、CI 炸」的盲区。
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
    echo 没有找到需要检查的源文件。
    exit /b 1
)
echo 检查 !FILECOUNT! 个文件

if "!FIX!"=="1" (
    echo 就地格式化...
    for /f "usebackq delims=" %%F in ("!FILELIST!") do (
        "!CLANG_FORMAT!" -i "%%F"
        if errorlevel 1 (
            del "!FILELIST!" >nul 2>&1
            echo clang-format 就地格式化失败：%%F
            popd
            exit /b 1
        )
    )
    echo 已就地格式化。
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
    echo 发现 !VIOLATIONS! 个文件格式违规（示例最多 20 行）。
    echo 用 -Fix 就地格式化后再提交。
    popd
    exit /b 1
)

echo clang-format 门禁通过。
popd
exit /b 0

rem ===== 子过程：把一个目录（或单个文件）的源文件追加到清单 =====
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
