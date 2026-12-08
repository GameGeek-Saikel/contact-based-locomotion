@echo off
chcp 65001 >nul
rem Capture the script directory first: shift also consumes %0, so reading %~dp0 later returns an argument path.
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file build.bat
rem @brief Import the Visual Studio toolchain environment, then drive CMake configure, build, and test.
rem
rem The local C++ toolchain lives inside Visual Studio BuildTools and is not on PATH, so vcvars64.bat
rem imports the environment before CMake runs. Search order and shared routines: lib\CblToolchain.bat.
rem
rem Usage:
rem   Build\build.bat -Action All
rem   Build\build.bat -Action Configure -SshGit
rem   Build\build.bat -Action Build -Preset dev -NoPause

rem Delay expansion stays off here: values exported by vcvars64.bat are written back verbatim so ! is not stripped.
setlocal EnableExtensions

set "ACTION=All"
set "PRESET=dev"
set "SSHGIT=0"
set "MIRROR="
set "NOPAUSE=0"
set "PARAMCOUNT=0"
if not defined MIRROR if defined CBL_GIT_MIRROR set "MIRROR=%CBL_GIT_MIRROR%"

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
if /i "%~1"=="-Mirror" (
    set "MIRROR=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-NoPause" (
    set "NOPAUSE=1"
    shift
    goto :parse
)
echo Unknown argument: %~1
echo Usage: build.bat -Action Configure^|Build^|Test^|All^|Clean -Preset dev^|debug^|release [-SshGit] [-Mirror URL] [-NoPause]
exit /b 2
:parsed

if /i "%ACTION%"=="configure" set "ACTION=Configure"
if /i "%ACTION%"=="build" set "ACTION=Build"
if /i "%ACTION%"=="test" set "ACTION=Test"
if /i "%ACTION%"=="all" set "ACTION=All"
if /i "%ACTION%"=="clean" set "ACTION=Clean"
if /i not "%ACTION%"=="Configure" if /i not "%ACTION%"=="Build" if /i not "%ACTION%"=="Test" if /i not "%ACTION%"=="All" if /i not "%ACTION%"=="Clean" (
    echo Unknown Action: %ACTION%
    echo Valid actions: Configure, Build, Test, All, Clean.
    exit /b 2
)
if /i not "%PRESET%"=="dev" if /i not "%PRESET%"=="debug" if /i not "%PRESET%"=="release" (
    echo Unknown Preset: %PRESET%
    echo Valid presets: dev, debug, release.
    exit /b 2
)

pushd "%SCRIPT_DIR%.." >nul
if errorlevel 1 (
    echo Cannot enter the repository root: %SCRIPT_DIR%..
    exit /b 1
)
set "REPO=%CD%"
set "PRESET_DIR=%REPO%\Build\out\%PRESET%"

rem A build or test without a configured preset first configures it. This is the launcher's
rem path after a clean checkout or after Build/out was removed.
if not exist "%PRESET_DIR%\CMakeCache.txt" if /i "%ACTION%"=="Build" set "ACTION=All"
if not exist "%PRESET_DIR%\CMakeCache.txt" if /i "%ACTION%"=="Test" set "ACTION=All"

if /i "%ACTION%"=="Clean" (
    if exist "%REPO%\Build\out" (
        rmdir /s /q "%REPO%\Build\out"
        if errorlevel 1 (
            echo Cannot remove %REPO%\Build\out: files are in use or access is denied.
            goto :fail
        )
        echo Removed %REPO%\Build\out
    )
    goto :done
)

call "%SCRIPT_DIR%lib\CblToolchain.bat" :SetGitNonInteractive

rem Restricted-network hint: printed only when no cache exists and dependencies must be downloaded.
if "%SSHGIT%"=="0" if not exist "%PRESET_DIR%\CMakeCache.txt" (
    echo Note: the first configure downloads dependencies. If GitHub HTTPS is unreachable, add -SshGit or -Mirror URL.
)

call "%SCRIPT_DIR%lib\CblToolchain.bat" :FindVcVars64
if errorlevel 1 (
    if defined CBL_VCVARS_ERROR echo %CBL_VCVARS_ERROR%
    echo vcvars64.bat not found. Install Visual Studio BuildTools with the C++ build tools, or point CBL_VCVARS64 at it.
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "toolchain"
    goto :fail
)
call "%SCRIPT_DIR%lib\CblToolchain.bat" :ImportVcVarsEnvironment
if errorlevel 1 (
    echo Cannot import the Visual Studio environment: %CBL_VCVARS%
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "toolchain"
    goto :fail
)
echo Toolchain: %CBL_VCVARS%

set "EXTRA_ARGS="
if "%SSHGIT%"=="1" (
    set "EXTRA_ARGS=-DCBL_GOOGLETEST_REPOSITORY=git@github.com:google/googletest.git -DCBL_SDL3_REPOSITORY=git@github.com:libsdl-org/SDL.git -DCBL_CGLTF_REPOSITORY=git@github.com:jkuhlmann/cgltf.git -DCBL_GLM_REPOSITORY=git@github.com:g-truc/glm.git -DCBL_STB_REPOSITORY=git@github.com:nothings/stb.git -DCBL_IMGUI_REPOSITORY=git@github.com:ocornut/imgui.git -DCBL_CNL_REPOSITORY=git@github.com:johnmcfarlane/cnl.git -DCBL_XXHASH_REPOSITORY=git@github.com:Cyan4973/xxHash.git -DCBL_GLAD_REPOSITORY=git@github.com:Dav1dde/glad.git"
)
rem Delay expansion is required from here to read variables inside blocks.
setlocal EnableDelayedExpansion

if defined MIRROR (
    if "!MIRROR:~-1!"=="/" set "MIRROR=!MIRROR:~0,-1!"
    set "EXTRA_ARGS=-DCBL_GOOGLETEST_REPOSITORY=!MIRROR!/google/googletest.git -DCBL_SDL3_REPOSITORY=!MIRROR!/libsdl-org/SDL.git -DCBL_CGLTF_REPOSITORY=!MIRROR!/jkuhlmann/cgltf.git -DCBL_GLM_REPOSITORY=!MIRROR!/g-truc/glm.git -DCBL_STB_REPOSITORY=!MIRROR!/nothings/stb.git -DCBL_IMGUI_REPOSITORY=!MIRROR!/ocornut/imgui.git -DCBL_CNL_REPOSITORY=!MIRROR!/johnmcfarlane/cnl.git -DCBL_XXHASH_REPOSITORY=!MIRROR!/Cyan4973/xxHash.git -DCBL_GLAD_REPOSITORY=!MIRROR!/Dav1dde/glad.git"
    echo Dependency mirror: !MIRROR!
)

if /i "!ACTION!"=="Configure" goto :do_configure
if /i "!ACTION!"=="All" goto :do_configure
goto :after_configure

:do_configure
rem Precheck GitHub HTTPS reachability.
rem When unreachable, git does not fail: it waits on the TCP connection indefinitely and configure hangs silently.
rem Probe once with a 5-second timeout to turn the hang into an immediate error.
if "!SSHGIT!"=="1" goto :configure_now
if exist "!PRESET_DIR!\CMakeCache.txt" goto :configure_now
set "CBL_HTTPS_URL=https://github.com"
set "CBL_HTTPS_TIMEOUT=5"
call "%SCRIPT_DIR%lib\CblToolchain.bat" :TestHttpsReachable
if "!CBL_HTTPS_REACHABLE!"=="0" (
    echo Cannot reach github.com:443. GitHub HTTPS is unreachable; use -SshGit to download dependencies over SSH.
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "network precheck"
    goto :fail
)
:configure_now
echo ===== CONFIGURE =====
rem Serialize dependency downloads: ninja drives FetchContent subbuilds in parallel, and concurrent
rem SSH connections to GitHub hit rate limits, stalling every clone at zero bytes. With parallelism at 1 they download one by one.
set "CMAKE_BUILD_PARALLEL_LEVEL=1"
cmake --preset "!PRESET!" !EXTRA_ARGS!
set "CONFIGURE_EXIT=!ERRORLEVEL!"
set "CMAKE_BUILD_PARALLEL_LEVEL="
if not "!CONFIGURE_EXIT!"=="0" (
    echo CMake configure failed.
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "configure"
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
    echo CMake build failed.
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "build"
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
    echo Tests failed.
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "test"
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
rem On double-click with no arguments, the window closes as soon as the script ends and errors flash by.
if "%NOPAUSE%"=="0" if "%PARAMCOUNT%"=="0" (
    echo Press any key to close this window...
    pause >nul
)
exit /b %EXITCODE%
