@echo off
chcp 65001 >nul
rem 先记下脚本目录：shift 会把 %0 也移走，之后再读 %~dp0 会变成参数路径。
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file cbl.bat
rem @brief 仓库的单一开发者入口：配置 / 构建 / 测试 / 门禁 / 格式 / 源码模式 / 产物检查 / 动画自检 / 运行 Demo。
rem
rem 这里只做分发：真正的构建逻辑在 build.bat / build-clang.bat，启动逻辑在 run-demo.bat。
rem 门禁脚本要打印诊断汇总并决定退出码，把它们搬进本文件只会让两处都需要维护。
rem
rem 用法：
rem   Build\cbl.bat -Task all
rem   Build\cbl.bat -Task anim
rem   Build\cbl.bat -Task run -Mode physics -Headless --frames 600
rem
rem -Task    configure / build / test / all / gate / format / lint / artifacts / anim / clean / run
rem -Preset  dev / debug / release（默认 dev；gate 用不到）
rem -SshGit  首次配置走 SSH 拉取依赖（HTTPS 被重置时用）
rem -Fix     format 任务原地格式化，而不是只检查
rem -Mode    run 任务选择 Demo 模式：integrated（默认）、animation、physics

setlocal EnableExtensions EnableDelayedExpansion

set "TASK=all"
set "PRESET=dev"
set "SSHGIT=0"
set "FIX=0"
set "MODE=integrated"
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
    echo 未知的 Task：%TASK%
    echo 可选：configure / build / test / all / gate / format / lint / artifacts / anim / clean / run
    exit /b 2
)
if /i not "%PRESET%"=="dev" if /i not "%PRESET%"=="debug" if /i not "%PRESET%"=="release" (
    echo 未知的 Preset：%PRESET%
    exit /b 2
)
if /i not "%MODE%"=="integrated" if /i not "%MODE%"=="animation" if /i not "%MODE%"=="physics" (
    echo 未知的 Mode：%MODE%
    exit /b 2
)

pushd "%SCRIPT_DIR%.." >nul
if errorlevel 1 (
    echo 无法进入仓库根目录。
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

rem ---- 配置 / 构建 / 测试 / 清理：交给 build.bat -------------------------
:task_build
set "BUILD_ACTION=All"
if /i "!TASK!"=="configure" set "BUILD_ACTION=Configure"
if /i "!TASK!"=="build" set "BUILD_ACTION=Build"
if /i "!TASK!"=="test" set "BUILD_ACTION=Test"
if /i "!TASK!"=="all" set "BUILD_ACTION=All"
if /i "!TASK!"=="clean" set "BUILD_ACTION=Clean"
set "BUILD_ARGS=-Action !BUILD_ACTION! -Preset !PRESET! -NoPause"
if "!SSHGIT!"=="1" if /i not "!BUILD_ACTION!"=="Clean" set "BUILD_ARGS=!BUILD_ARGS! -SshGit"
call "%SCRIPT_DIR%build.bat" !BUILD_ARGS!
if errorlevel 1 goto :fail
goto :done

rem ---- clang 门禁 --------------------------------------------------------
:task_gate
call "%SCRIPT_DIR%build-clang.bat" -Action All
if errorlevel 1 goto :fail
goto :done

rem ---- 格式化门禁 --------------------------------------------------------
:task_format
if "!FIX!"=="1" (
    call "%SCRIPT_DIR%format-check.bat" -Fix
) else (
    call "%SCRIPT_DIR%format-check.bat"
)
if errorlevel 1 goto :fail
goto :done

rem ---- 源码模式扫描（跨平台 PowerShell 脚本，CTest 的 SourcePatterns 也用它）--
:task_lint
call "%SCRIPT_DIR%lint-source-patterns.bat"
if errorlevel 1 goto :fail
goto :done

rem ---- 产物检查：仓库里不允许出现构建产物或跟踪 Build/out ----------------
:task_artifacts
set "TRACKED=%TEMP%\cbl-tracked-%RANDOM%-%RANDOM%.txt"
set "OFFENDERS=%TEMP%\cbl-offenders-%RANDOM%-%RANDOM%.txt"
git -c "safe.directory=%REPO%" ls-files > "!TRACKED!"
if errorlevel 1 (
    echo git ls-files 失败：%REPO% 不是可读的 git 仓库。
    del "!TRACKED!" >nul 2>&1
    goto :fail
)
findstr /I /R /C:"\.exe$" /C:"\.dll$" /C:"\.lib$" /C:"\.obj$" /C:"\.o$" /C:"\.pdb$" /C:"\.ilk$" /C:"\.exp$" /C:"\.so$" /C:"\.dylib$" /C:"\.a$" /C:"\.ipdb$" /C:"\.iobj$" "!TRACKED!" > "!OFFENDERS!"
if not errorlevel 1 (
    echo 构建产物被提交进仓库（应只存在于 Build/out）：
    type "!OFFENDERS!"
    del "!TRACKED!" >nul 2>&1
    del "!OFFENDERS!" >nul 2>&1
    goto :fail
)
findstr /I /R /C:"^Build/out/" "!TRACKED!" > "!OFFENDERS!"
if not errorlevel 1 (
    echo Build/out 下有文件被跟踪：
    type "!OFFENDERS!"
    del "!TRACKED!" >nul 2>&1
    del "!OFFENDERS!" >nul 2>&1
    goto :fail
)
del "!TRACKED!" >nul 2>&1
del "!OFFENDERS!" >nul 2>&1
echo OK：仓库内没有构建产物。
goto :done

rem ---- 动画自检 ----------------------------------------------------------
:task_anim
call "%SCRIPT_DIR%run-demo.bat" -Check -NoPause
if errorlevel 1 goto :fail
goto :done

rem ---- 构建并启动 Demo ---------------------------------------------------
:task_run
call "%SCRIPT_DIR%build.bat" -Action Build -Preset !PRESET! -NoPause
if errorlevel 1 goto :fail
set "EXE=%REPO%\Build\out\!PRESET!\Demo\CBLDemo.exe"
if not exist "!EXE!" (
    echo 找不到 !EXE!。检查该预设缓存里的 CBL_BUILD_DEMO 是否为 ON。
    goto :fail
)
set "RUN_ARGS=--mode !MODE!"
if "!HEADLESS!"=="1" set "RUN_ARGS=!RUN_ARGS! --headless"
if /i "!MODE!"=="integrated" (
    set "RUN_ARGS=!RUN_ARGS! --mm"
    echo !APPARGS! | findstr /C:"--no-mm" >nul
    if errorlevel 1 set "RUN_ARGS=!RUN_ARGS! --camera-relative"
)
set "RUN_ARGS=!RUN_ARGS! !APPARGS!"
if "!DETACHED!"=="1" (
    start "" "!EXE!" !RUN_ARGS!
) else (
    "!EXE!" !RUN_ARGS!
    if errorlevel 1 goto :fail
)
goto :done

:fail
set "EXITCODE=1"
goto :finish

:done
set "EXITCODE=0"

:finish
popd
rem 双击启动（无参数）时停在结束处，避免报错信息随窗口一起消失。
if "%NOPAUSE%"=="0" if "%PARAMCOUNT%"=="0" (
    echo 按任意键关闭窗口...
    pause >nul
)
exit /b %EXITCODE%
