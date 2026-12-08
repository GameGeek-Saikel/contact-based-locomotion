@echo off
chcp 65001 >nul
rem Capture the script directory first: shift also consumes %0, so reading %~dp0 later returns an argument path.
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file cbl.bat
rem @brief Single developer entry point: configure / build / test / gate / format / source patterns / artifacts / animation self-check / run demo.
rem
rem This file only dispatches: build logic lives in build.bat and build-clang.bat, launch logic in run-demo.bat.
rem Gate scripts print diagnostics and decide exit codes; moving them here would mean maintaining both copies.
rem
rem Usage:
rem   Build\cbl.bat -Task all
rem   Build\cbl.bat -Task anim                    demo layer self-check + screenshot
rem   Build\cbl.bat -Task run -Mode fused         Demo body (default)
rem   Build\cbl.bat -Task run -Mode physics       pure physics, one animation at a time
rem   Build\cbl.bat -Task run -Mode animation     pure animation, PCMF motion-field layer
rem
rem -Task    configure / build / test / all / gate / format / lint / artifacts / anim / clean / run
rem -Preset  dev / debug / release (default dev; unused by gate)
rem -SshGit  download dependencies over SSH on the first configure (use when HTTPS is reset)
rem -Mirror  dependency mirror URL, for example https://ghproxy.net/https://github.com
rem -Fix     format task rewrites files in place instead of only checking them
rem -Mode    demo mode: physics (default), fused, animation
rem
rem Other arguments pass through unchanged, for example:
rem   Build\cbl.bat -Task run -Mode physics -Headless --terrain stairs
rem   Build\cbl.bat -Task run -Mode animation -Hidden --frames 600

setlocal EnableExtensions EnableDelayedExpansion

set "TASK=all"
set "PRESET=dev"
set "SSHGIT=0"
set "MIRROR="
if defined CBL_GIT_MIRROR set "MIRROR=%CBL_GIT_MIRROR%"
set "FIX=0"
set "MODE=physics"
set "HEADLESS=0"
set "DETACHED=0"
set "NOPAUSE=0"
set "APPARGS="
set "PARAMCOUNT=0"

:parse
if "%~1"=="" goto :parsed
set "PARAMCOUNT=1"
if /i "%~1"=="-Task" (
    set "TASK=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-Preset" (
    set "PRESET=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-SshGit" (
    set "SSHGIT=1"
    shift
    goto :parse
)
if /i "%~1"=="-Mirror" (
    set "MIRROR=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-Fix" (
    set "FIX=1"
    shift
    goto :parse
)
if /i "%~1"=="-Mode" (
    set "MODE=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-Headless" (
    set "HEADLESS=1"
    shift
    goto :parse
)
if /i "%~1"=="-Detached" (
    set "DETACHED=1"
    shift
    goto :parse
)
if /i "%~1"=="-NoPause" (
    set "NOPAUSE=1"
    shift
    goto :parse
)
set "APPARGS=!APPARGS! "%~1""
shift
goto :parse
:parsed

if /i not "%TASK%"=="configure" if /i not "%TASK%"=="build" if /i not "%TASK%"=="test" if /i not "%TASK%"=="all" if /i not "%TASK%"=="gate" if /i not "%TASK%"=="format" if /i not "%TASK%"=="lint" if /i not "%TASK%"=="artifacts" if /i not "%TASK%"=="anim" if /i not "%TASK%"=="clean" if /i not "%TASK%"=="run" (
    echo Unknown Task: %TASK%
    echo Valid values: configure / build / test / all / gate / format / lint / artifacts / anim / clean / run
    exit /b 2
)
if /i not "%PRESET%"=="dev" if /i not "%PRESET%"=="debug" if /i not "%PRESET%"=="release" (
    echo Unknown Preset: %PRESET%
    echo Valid presets: dev, debug, release.
    exit /b 2
)
if /i not "%MODE%"=="fused" if /i not "%MODE%"=="animation" if /i not "%MODE%"=="physics" (
    echo Unknown Mode: %MODE%
    echo Valid modes: fused, animation, physics.
    exit /b 2
)

pushd "%SCRIPT_DIR%.." >nul
if errorlevel 1 (
    echo Cannot enter the repository root.
    exit /b 1
)
set "REPO=%CD%"

if /i "!TASK!"=="configure" goto :task_build
if /i "!TASK!"=="build" goto :task_build
if /i "!TASK!"=="test" goto :task_build
if /i "!TASK!"=="all" goto :task_build
if /i "!TASK!"=="clean" goto :task_build
if /i "!TASK!"=="gate" goto :task_gate
if /i "!TASK!"=="format" goto :task_format
if /i "!TASK!"=="lint" goto :task_lint
if /i "!TASK!"=="artifacts" goto :task_artifacts
if /i "!TASK!"=="anim" goto :task_anim
if /i "!TASK!"=="run" goto :task_run
goto :fail

rem ---- Configure / build / test / clean: delegated to build.bat ------------------
:task_build
set "BUILD_ACTION=All"
if /i "!TASK!"=="configure" set "BUILD_ACTION=Configure"
if /i "!TASK!"=="build" set "BUILD_ACTION=Build"
if /i "!TASK!"=="test" set "BUILD_ACTION=Test"
if /i "!TASK!"=="all" set "BUILD_ACTION=All"
if /i "!TASK!"=="clean" set "BUILD_ACTION=Clean"
set "BUILD_ARGS=-Action !BUILD_ACTION! -Preset !PRESET! -NoPause"
if "!SSHGIT!"=="1" if /i not "!BUILD_ACTION!"=="Clean" set "BUILD_ARGS=!BUILD_ARGS! -SshGit"
if defined MIRROR if /i not "!BUILD_ACTION!"=="Clean" set "BUILD_ARGS=!BUILD_ARGS! -Mirror !MIRROR!"
call "%SCRIPT_DIR%build.bat" !BUILD_ARGS!
if errorlevel 1 goto :fail
goto :done

rem ---- clang gate -----------------------------------------------------------
:task_gate
call "%SCRIPT_DIR%build-clang.bat" -Action All
if errorlevel 1 goto :fail
goto :done

rem ---- format gate ----------------------------------------------------------
:task_format
if "!FIX!"=="1" (
    call "%SCRIPT_DIR%format-check.bat" -Fix
) else (
    call "%SCRIPT_DIR%format-check.bat"
)
if errorlevel 1 goto :fail
goto :done

rem ---- Source pattern scan (cross-platform script, also used by the CTest SourcePatterns test) ----
:task_lint
call "%SCRIPT_DIR%lint-source-patterns.bat"
if errorlevel 1 goto :fail
goto :done

rem ---- Artifact check: no build outputs or tracked Build/out files in the repository ----
:task_artifacts
set "TRACKED=%TEMP%\cbl-tracked-%RANDOM%-%RANDOM%.txt"
set "OFFENDERS=%TEMP%\cbl-offenders-%RANDOM%-%RANDOM%.txt"
git -c "safe.directory=%REPO:\=/%" ls-files > "!TRACKED!"
if errorlevel 1 (
    echo git ls-files failed: %REPO% is not a readable git repository.
    del "!TRACKED!" >nul 2>&1
    goto :fail
)
findstr /I /R /C:"\.exe$" /C:"\.dll$" /C:"\.lib$" /C:"\.obj$" /C:"\.o$" /C:"\.pdb$" /C:"\.ilk$" /C:"\.exp$" /C:"\.so$" /C:"\.dylib$" /C:"\.a$" /C:"\.ipdb$" /C:"\.iobj$" "!TRACKED!" > "!OFFENDERS!"
if not errorlevel 1 (
    echo Build artifacts are committed to the repository; they belong only in Build/out:
    type "!OFFENDERS!"
    del "!TRACKED!" >nul 2>&1
    del "!OFFENDERS!" >nul 2>&1
    goto :fail
)
findstr /I /R /C:"^Build/out/" "!TRACKED!" > "!OFFENDERS!"
if not errorlevel 1 (
    echo Files under Build/out are tracked:
    type "!OFFENDERS!"
    del "!TRACKED!" >nul 2>&1
    del "!OFFENDERS!" >nul 2>&1
    goto :fail
)
del "!TRACKED!" >nul 2>&1
del "!OFFENDERS!" >nul 2>&1
echo OK: no build artifacts in the repository.
goto :done

rem ---- Demo self-check -------------------------------------------------------
:task_anim
call "%SCRIPT_DIR%run-demo.bat" -Check -NoPause
if errorlevel 1 goto :fail
goto :done

rem ---- Build and launch the demo ---------------------------------------------
:task_run
set "RUN_BUILD_ARGS=-Action Build -Preset !PRESET! -NoPause"
if defined MIRROR set "RUN_BUILD_ARGS=!RUN_BUILD_ARGS! -Mirror !MIRROR!"
call "%SCRIPT_DIR%build.bat" !RUN_BUILD_ARGS!
if errorlevel 1 goto :fail
set "EXE=%REPO%\Build\out\!PRESET!\Demo\CBLDemo.exe"
if not exist "!EXE!" (
    echo !EXE! not found. Check that CBL_BUILD_DEMO is ON in this preset's cache.
    goto :fail
)
set "RUN_ARGS=--mode !MODE!"
if "!HEADLESS!"=="1" set "RUN_ARGS=!RUN_ARGS! --headless"
set "RUN_ARGS=!RUN_ARGS! !APPARGS!"
if "!DETACHED!"=="1" (
    start "" "!EXE!" !RUN_ARGS!
) else (
    "!EXE!" !RUN_ARGS!
    set "RUN_EXIT=!ERRORLEVEL!"
    if not "!RUN_EXIT!"=="0" (
        echo Demo exited with code !RUN_EXIT!.
        rem Process exit codes arrive as signed 32-bit values in cmd; accept both spellings.
        if "!RUN_EXIT!"=="-1073741571" echo The demo crashed with a stack overflow ^(0xC00000FD^).
        if "!RUN_EXIT!"=="3221225725" echo The demo crashed with a stack overflow ^(0xC00000FD^).
        goto :fail
    )
)
goto :done

:fail
set "EXITCODE=1"
goto :finish

:done
set "EXITCODE=0"

:finish
popd
rem On double-click with no arguments, pause at the end so error messages do not vanish with the window.
if "%NOPAUSE%"=="0" if "%PARAMCOUNT%"=="0" (
    echo Press any key to close this window...
    pause >nul
)
exit /b %EXITCODE%
