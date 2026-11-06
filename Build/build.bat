@echo off
chcp 65001 >nul
rem 先记下脚本目录：shift 会把 %0 也移走，之后再读 %~dp0 会变成参数路径。
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file build.bat
rem @brief 注入 Visual Studio 工具链环境并驱动 CMake 配置、构建与测试。
rem
rem 本机 C++ 工具链装在 Visual Studio BuildTools 内、不在 PATH 上，所以先由 vcvars64.bat
rem 导入环境，再调用 CMake。vcvars64.bat 的查找顺序与共享例程见 lib\CblToolchain.bat。
rem
rem 用法：
rem   Build\build.bat -Action All
rem   Build\build.bat -Action Configure -SshGit
rem   Build\build.bat -Action Build -Preset dev -NoPause

rem 先不开延迟展开：vcvars64.bat 导出的值原样写回环境，避免 ! 被吞掉。
setlocal EnableExtensions

set "ACTION=All"
set "PRESET=dev"
set "SSHGIT=0"
set "NOPAUSE=0"
set "PARAMCOUNT=0"

:parse
if "%~1"=="" goto :parsed
set "PARAMCOUNT=1"
if /i "%~1"=="-Action" (
    set "ACTION=%~2"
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
if /i "%~1"=="-NoPause" (
    set "NOPAUSE=1"
    shift
    goto :parse
)
echo 未知参数：%~1
echo 用法：build.bat -Action Configure^|Build^|Test^|All^|Clean -Preset dev^|debug^|release [-SshGit] [-NoPause]
exit /b 2
:parsed

if /i "%ACTION%"=="configure" set "ACTION=Configure"
if /i "%ACTION%"=="build" set "ACTION=Build"
if /i "%ACTION%"=="test" set "ACTION=Test"
if /i "%ACTION%"=="all" set "ACTION=All"
if /i "%ACTION%"=="clean" set "ACTION=Clean"
if /i not "%ACTION%"=="Configure" if /i not "%ACTION%"=="Build" if /i not "%ACTION%"=="Test" if /i not "%ACTION%"=="All" if /i not "%ACTION%"=="Clean" (
    echo 未知的 Action：%ACTION%
    exit /b 2
)
if /i not "%PRESET%"=="dev" if /i not "%PRESET%"=="debug" if /i not "%PRESET%"=="release" (
    echo 未知的 Preset：%PRESET%
    exit /b 2
)

pushd "%SCRIPT_DIR%.." >nul
if errorlevel 1 (
    echo 无法进入仓库根目录：%SCRIPT_DIR%..
    exit /b 1
)
set "REPO=%CD%"
set "PRESET_DIR=%REPO%\Build\out\%PRESET%"

if /i "%ACTION%"=="Clean" (
    if exist "%REPO%\Build\out" (
        rmdir /s /q "%REPO%\Build\out"
        if errorlevel 1 (
            echo 无法清除 %REPO%\Build\out：文件被占用或权限不足。
            goto :fail
        )
        echo 已清除 %REPO%\Build\out
    )
    goto :done
)

call "%SCRIPT_DIR%lib\CblToolchain.bat" :SetGitNonInteractive

rem 受限网络下的提示：只在尚未配置、确实要联网拉取依赖时才打印。
if "%SSHGIT%"=="0" if not exist "%PRESET_DIR%\CMakeCache.txt" (
    echo 提示: 首次配置需要联网拉取依赖。若 GitHub 的 HTTPS 不可达，请加 -SshGit。
)

call "%SCRIPT_DIR%lib\CblToolchain.bat" :FindVcVars64
if errorlevel 1 (
    if defined CBL_VCVARS_ERROR echo %CBL_VCVARS_ERROR%
    echo 未找到 vcvars64.bat，请安装 Visual Studio BuildTools（含 C++ 生成工具），或用 CBL_VCVARS64 指定。
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "工具链"
    goto :fail
)
call "%SCRIPT_DIR%lib\CblToolchain.bat" :ImportVcVarsEnvironment
if errorlevel 1 (
    echo 无法导入 Visual Studio 环境：%CBL_VCVARS%
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "工具链"
    goto :fail
)
echo 工具链: %CBL_VCVARS%

set "EXTRA_ARGS="
if "%SSHGIT%"=="1" (
    set "EXTRA_ARGS=-DCBL_GOOGLETEST_REPOSITORY=git@github.com:google/googletest.git -DCBL_SDL3_REPOSITORY=git@github.com:libsdl-org/SDL.git -DCBL_CGLTF_REPOSITORY=git@github.com:jkuhlmann/cgltf.git -DCBL_GLM_REPOSITORY=git@github.com:g-truc/glm.git -DCBL_STB_REPOSITORY=git@github.com:nothings/stb.git -DCBL_IMGUI_REPOSITORY=git@github.com:ocornut/imgui.git -DCBL_CNL_REPOSITORY=git@github.com:johnmcfarlane/cnl.git -DCBL_XXHASH_REPOSITORY=git@github.com:Cyan4973/xxHash.git -DCBL_GLAD_REPOSITORY=git@github.com:Dav1dde/glad.git"
)

rem 从这里开始需要块内读取变量，开延迟展开。
setlocal EnableDelayedExpansion

if /i "!ACTION!"=="Configure" goto :do_configure
if /i "!ACTION!"=="All" goto :do_configure
goto :after_configure

:do_configure
rem 预检 GitHub 的 HTTPS 可达性。
rem 不可达时 git 不会报错，而是停在 TCP 连接上无限期等待，表现为配置阶段毫无输出地卡住。
rem 先用 5 秒超时探一次，把「挂住」变成「立刻报错」。
if "!SSHGIT!"=="1" goto :configure_now
if exist "!PRESET_DIR!\CMakeCache.txt" goto :configure_now
set "CBL_HTTPS_URL=https://github.com"
set "CBL_HTTPS_TIMEOUT=5"
call "%SCRIPT_DIR%lib\CblToolchain.bat" :TestHttpsReachable
if "!CBL_HTTPS_REACHABLE!"=="0" (
    echo 无法连接 github.com:443。本机 HTTPS 到 GitHub 不可达，请改用 -SshGit 通过 SSH 拉取依赖。
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "网络预检"
    goto :fail
)
:configure_now
echo ===== CONFIGURE =====
rem 依赖拉取串行化：FetchContent 的子构建由 ninja 并行驱动，并发打开多个到 GitHub 的
rem SSH 连接会触发对端限流，表现是所有 clone 都停在零字节上不动。并行度压到 1 后逐个拉取。
set "CMAKE_BUILD_PARALLEL_LEVEL=1"
cmake --preset "!PRESET!" !EXTRA_ARGS!
set "CONFIGURE_EXIT=!ERRORLEVEL!"
set "CMAKE_BUILD_PARALLEL_LEVEL="
if not "!CONFIGURE_EXIT!"=="0" (
    echo CMake 配置失败。
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "配置"
    goto :fail
)
:after_configure

if /i "!ACTION!"=="Build" goto :do_build
if /i "!ACTION!"=="All" goto :do_build
goto :after_build

:do_build
echo ===== BUILD =====
cmake --build --preset "!PRESET!"
if errorlevel 1 (
    echo CMake 构建失败。
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "构建"
    goto :fail
)
:after_build

if /i "!ACTION!"=="Test" goto :do_test
if /i "!ACTION!"=="All" goto :do_test
goto :done

:do_test
echo ===== TEST =====
ctest --preset "!PRESET!"
if errorlevel 1 (
    echo 测试失败。
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "测试"
    goto :fail
)
goto :done

:fail
set "EXITCODE=1"
goto :finish

:done
set "EXITCODE=0"

:finish
popd
rem 双击启动时（没有绑定任何参数）窗口会在脚本结束后立刻关闭，错误信息一闪而过。
if "%NOPAUSE%"=="0" if "%PARAMCOUNT%"=="0" (
    echo 按任意键关闭窗口...
    pause >nul
)
exit /b %EXITCODE%
