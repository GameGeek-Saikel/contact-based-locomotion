@echo off
chcp 65001 >nul
rem Capture the script directory first: shift also consumes %0, so reading %~dp0 later returns an argument path.
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file build-clang.bat
rem @brief Rerun the CI-equivalent strict GNU warning gate with LLVM clang-cl (the clang side of the local two-compiler gate).
rem
rem The local C++ toolchain lives inside Visual Studio BuildTools and is not on PATH, so vcvars64.bat imports
rem the environment before CMake runs, the same path as the sibling script Build/build.bat (MSVC gate).
rem
rem Division of labor:
rem   * Build/build.bat       MSVC gate: /W4 /WX, runs all tests.
rem   * Build/build-clang.bat clang gate: clang-cl with a strict GNU-style set over Cbl/, Test/, Benchmarks/, Demo/.
rem
rem Two clang-cl details to remember:
rem   1. The clang-cl driver maps -Wall to -Weverything (equivalent to /Wall), not to GNU -Wall;
rem      pass -Xclang -Wall here to give GNU -Wall directly to cc1.
rem   2. Do not put -Werror in CMAKE_C_FLAGS: CMake compiler feature probes treat it as a failure.
rem      CBL_WARNINGS_AS_ERRORS=ON appends /WX per target instead.
rem
rem Usage:
rem   Build\build-clang.bat -Action All
rem   Build\build-clang.bat -ClangRoot "C:\LLVM" -Action Configure
rem   Build\build-clang.bat -BuildDir Build/out/clang -Action Test

setlocal EnableExtensions EnableDelayedExpansion

set "CLANG_ROOT="
set "ACTION=All"
set "BUILD_DIR=Build/out/clang"

:parse
if "%~1"=="" goto :parsed
if /i "%~1"=="-ClangRoot" (
    set "CLANG_ROOT=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-Action" (
    set "ACTION=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-BuildDir" (
    set "BUILD_DIR=%~2"
    shift
    shift
    goto :parse
)
echo Unknown argument: %~1
echo Usage: build-clang.bat [-ClangRoot PATH] [-Action Configure^|Build^|Test^|All] [-BuildDir PATH]
exit /b 2
:parsed

if /i "%ACTION%"=="configure" set "ACTION=Configure"
if /i "%ACTION%"=="build" set "ACTION=Build"
if /i "%ACTION%"=="test" set "ACTION=Test"
if /i "%ACTION%"=="all" set "ACTION=All"
if /i not "%ACTION%"=="Configure" if /i not "%ACTION%"=="Build" if /i not "%ACTION%"=="Test" if /i not "%ACTION%"=="All" (
    echo Unknown Action: %ACTION%
    echo Valid actions: Configure, Build, Test, All.
    exit /b 2
)

pushd "%SCRIPT_DIR%.." >nul
if errorlevel 1 (
    echo Cannot enter the repository root.
    exit /b 1
)
set "REPO=%CD%"

rem ===== clang root =====
if not defined CLANG_ROOT set "CLANG_ROOT=%CBL_CLANG_ROOT%"
if not defined CLANG_ROOT set "CLANG_ROOT=D:\Program\LLVM"
if not exist "%CLANG_ROOT%" (
    echo clang root does not exist: %CLANG_ROOT%. Pass -ClangRoot or set CBL_CLANG_ROOT to the LLVM install directory.
    goto :fail
)
set "CLANG_EXE=%CLANG_ROOT%\bin\clang-cl.exe"
if not exist "%CLANG_EXE%" (
    echo %CLANG_EXE% not found. Make sure -ClangRoot points to the LLVM install root.
    goto :fail
)
rem Forward slashes are safer in CMake -D arguments; backslashes are treated as escapes.
set "CLANG_EXE_ARG=%CLANG_EXE:\=/%"

rem ===== build directory =====
echo %BUILD_DIR% | findstr /R "^[A-Za-z]:" >nul
if errorlevel 1 (
    set "BUILD_DIR_FULL=%REPO%\%BUILD_DIR%"
) else (
    set "BUILD_DIR_FULL=%BUILD_DIR%"
)

rem ===== Visual Studio environment =====
call "%SCRIPT_DIR%lib\CblToolchain.bat" :SetGitNonInteractive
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
where cmake >nul 2>&1
if errorlevel 1 (
    echo cmake is still not found after importing the Visual Studio environment. Make sure BuildTools includes the CMake component.
    goto :fail
)

rem VS install root: four levels up from ...\<VS>\VC\Auxiliary\Build\vcvars64.bat.
for %%A in ("%CBL_VCVARS%") do set "VC_BUILD_DIR=%%~dpA"
pushd "%VC_BUILD_DIR%..\..\.." >nul
if errorlevel 1 (
    echo Cannot locate the Visual Studio install root: %CBL_VCVARS%
    goto :fail
)
set "VS_ROOT=%CD%"
popd

set "CLANG_VERSION="
for /f "delims=" %%V in ('"!CLANG_EXE!" --version 2^>^&1') do if not defined CLANG_VERSION set "CLANG_VERSION=%%V"

rem ===== generator and toolchain selection =====
rem Preferred: the ClangCL toolset bundled with VS, which places clang-cl.exe under VC\Tools\Llvm.
rem Fallback (the path used on this machine): Ninja with an explicit clang-cl.
set "VS_CLANGCL="
if exist "%VS_ROOT%\VC\Tools\Llvm\x64\bin\clang-cl.exe" set "VS_CLANGCL=%VS_ROOT%\VC\Tools\Llvm\x64\bin\clang-cl.exe"
if not defined VS_CLANGCL if exist "%VS_ROOT%\VC\Tools\Llvm\bin\clang-cl.exe" set "VS_CLANGCL=%VS_ROOT%\VC\Tools\Llvm\bin\clang-cl.exe"
set "VS_GENERATOR="
echo "%VS_ROOT%" | findstr /I /C:"\Microsoft Visual Studio\17\" >nul && set "VS_GENERATOR=Visual Studio 17 2022"
echo "%VS_ROOT%" | findstr /I /C:"\Microsoft Visual Studio\18\" >nul && set "VS_GENERATOR=Visual Studio 18 2026"

set "GEN_ARGS="
set "BUILD_CONFIG_ARGS="
set "TEST_CONFIG_ARGS="
set "TOOLCHAIN_DESC="
if defined VS_CLANGCL if defined VS_GENERATOR (
    set "GEN_ARGS=-G "!VS_GENERATOR!" -A x64 -T ClangCL"
    set "BUILD_CONFIG_ARGS=--config RelWithDebInfo"
    set "TEST_CONFIG_ARGS=-C RelWithDebInfo"
    set "TOOLCHAIN_DESC=Visual Studio generator + -T ClangCL (VS-bundled clang-cl: !VS_CLANGCL!)"
    goto :toolchain_ready
)
set "NINJA="
for /f "delims=" %%N in ('where ninja 2^>nul') do if not defined NINJA set "NINJA=%%N"
if not defined NINJA if exist "%VS_ROOT%\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja\ninja.exe" set "NINJA=%VS_ROOT%\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja\ninja.exe"
if not defined NINJA (
    echo ninja.exe not found on PATH or in the VS bundle. Install Ninja, or add the ClangCL toolset with the VS installer.
    goto :fail
)
set "NINJA_ARG=!NINJA:\=/!"
rem Paths contain spaces (for example Microsoft Visual Studio), so every -D argument needs its own quotes;
rem otherwise the command line splits them at the space and CMake receives a truncated path.
set GEN_ARGS=-G Ninja "-DCMAKE_MAKE_PROGRAM=!NINJA_ARG!" "-DCMAKE_C_COMPILER=!CLANG_EXE_ARG!" "-DCMAKE_CXX_COMPILER=!CLANG_EXE_ARG!"
if defined VS_CLANGCL (
    set "TOOLCHAIN_DESC=Ninja + explicit clang-cl (VS ClangCL installed, but the VS major version maps to no CMake generator name)"
) else (
    set "TOOLCHAIN_DESC=Ninja + explicit clang-cl (VS ClangCL toolset not installed, so -T ClangCL is unavailable)"
)
:toolchain_ready

rem ===== strict GNU warning set matching CI and GCC =====
rem -Xclang -Wall is explained in the file header. -Wtype-limits is the GCC spelling; clang maps it to -Wtautological-type-limit-compare,
rem so it must be listed explicitly: neither -Wtautological-compare nor GNU -Wall / -Wextra enables it.
set "STRICT_FLAGS=-Xclang -Wall -Wextra -Wpedantic -Wunused-const-variable -Wignored-attributes -Wattributes -Wtautological-compare -Wtype-limits"

echo Repository root: %REPO%
echo clang-cl:        %CLANG_EXE%
echo clang version:   %CLANG_VERSION%
echo Generator:       %TOOLCHAIN_DESC%
echo Build directory: %BUILD_DIR_FULL%
echo Strict warnings: %STRICT_FLAGS%
echo -Werror equivalent: CBL_WARNINGS_AS_ERRORS=ON appends /WX to CBL targets; clang-cl /WX means -Werror

if not exist "%BUILD_DIR_FULL%" mkdir "%BUILD_DIR_FULL%"
set "CONFIG_LOG=%BUILD_DIR_FULL%\clang-gate-configure.log"
set "BUILD_LOG=%BUILD_DIR_FULL%\clang-gate-build.log"
set "TEST_LOG=%BUILD_DIR_FULL%\clang-gate-ctest.log"

set "CONFIGURE_OK=1"
set "BUILD_OK=1"
set "TEST_OK=1"
set "CONFIGURE_RAN=0"
set "BUILD_RAN=0"
set "TEST_RAN=0"
set "CBL_DIAG=0"
set "THIRD_DIAG=0"
set "OTHER_DIAG=0"
set "CTEST_SUMMARY="
set "CTEST_FAILURES="

if /i "!ACTION!"=="Configure" goto :do_configure
if /i "!ACTION!"=="All" goto :do_configure
goto :after_configure

:do_configure
if exist "%BUILD_DIR_FULL%\CMakeCache.txt" goto :configure_now
echo Note: the first configure downloads GoogleTest and demo dependencies: SDL3, glm, cgltf, stb, ImGui. If GitHub HTTPS is unreachable, reuse the MSVC dependency cache or switch to SSH.
set "CBL_HTTPS_URL=https://github.com"
set "CBL_HTTPS_TIMEOUT=5"
call "%SCRIPT_DIR%lib\CblToolchain.bat" :TestHttpsReachable
if "!CBL_HTTPS_REACHABLE!"=="0" (
    echo Cannot reach github.com:443. GitHub HTTPS is unreachable and the first configure of the clang build directory must download dependencies.
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "network precheck"
    goto :fail
)
:configure_now
set "CONFIGURE_RAN=1"
echo.
echo ===== CONFIGURE [clang] =====
cmake -S "%REPO%" -B "%BUILD_DIR_FULL%" !GEN_ARGS! -DCMAKE_BUILD_TYPE=RelWithDebInfo "-DCMAKE_C_FLAGS=!STRICT_FLAGS!" "-DCMAKE_CXX_FLAGS=!STRICT_FLAGS!" -DCBL_BUILD_DEMO=ON -DCBL_BUILD_TESTS=ON -DCBL_BUILD_BENCH=ON -DCBL_WARNINGS_AS_ERRORS=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON > "!CONFIG_LOG!" 2>&1
set "CONFIGURE_EXIT=!ERRORLEVEL!"
type "!CONFIG_LOG!"
if not "!CONFIGURE_EXIT!"=="0" (
    set "CONFIGURE_OK=0"
    echo CMake configure failed. Exit code: !CONFIGURE_EXIT!.
) else (
    echo CMake configure succeeded.
)
:after_configure

if /i "!ACTION!"=="Build" goto :do_build
if /i "!ACTION!"=="All" goto :do_build
goto :after_build

:do_build
if "!CONFIGURE_OK!"=="0" (
    set "BUILD_OK=0"
    echo Skipping BUILD: configure did not succeed.
) else (
    set "BUILD_RAN=1"
    echo.
    echo ===== BUILD [clang] =====
    cmake --build "%BUILD_DIR_FULL%" !BUILD_CONFIG_ARGS! > "!BUILD_LOG!" 2>&1
    set "BUILD_EXIT=!ERRORLEVEL!"
    type "!BUILD_LOG!"
    if not "!BUILD_EXIT!"=="0" (
        set "BUILD_OK=0"
        echo CMake build failed. Exit code: !BUILD_EXIT!.
    ) else (
        echo CMake build succeeded.
    )
)
:after_build

if /i "!ACTION!"=="Test" goto :do_test
if /i "!ACTION!"=="All" goto :do_test
goto :after_test

:do_test
if "!BUILD_OK!"=="0" (
    set "TEST_OK=0"
    echo Skipping TEST: build did not succeed.
) else (
    where ctest >nul 2>&1
    if errorlevel 1 (
        set "TEST_OK=0"
        echo ctest not found. Make sure BuildTools includes the CMake component.
    ) else (
        set "TEST_RAN=1"
        echo.
        echo ===== TEST [clang] =====
        ctest --test-dir "!BUILD_DIR_FULL!" --output-on-failure !TEST_CONFIG_ARGS! > "!TEST_LOG!" 2>&1
        set "TEST_EXIT=!ERRORLEVEL!"
        type "!TEST_LOG!"
        if not "!TEST_EXIT!"=="0" (
            set "TEST_OK=0"
            echo ctest failed. Exit code: !TEST_EXIT!.
        ) else (
            echo ctest passed.
        )
    )
)
:after_test

rem ===== diagnostics summary =====
rem Scan only the logs of stages that actually ran, so stale logs from an earlier build are not counted.
if "!CONFIGURE_RAN!"=="1" call :ScanLog "!CONFIG_LOG!"
if "!BUILD_RAN!"=="1" call :ScanLog "!BUILD_LOG!"

echo.
echo ===== CLANG gate diagnostics: this clang build =====
echo   New CBL warnings/errors: !CBL_DIAG!
echo   Third-party / generated code: !THIRD_DIAG!; informational only, not counted by the gate
if not "!OTHER_DIAG!"=="0" echo   Linker / CMake: !OTHER_DIAG!

if "!TEST_RAN!"=="1" if exist "!TEST_LOG!" (
    for /f "usebackq delims=" %%L in (`findstr /I /C:"tests passed" /C:"tests failed" "!TEST_LOG!"`) do set "CTEST_SUMMARY=%%L"
)

set "CONFIGURE_STATE=Not run"
if "!CONFIGURE_RAN!"=="1" set "CONFIGURE_STATE=Succeeded"
if "!CONFIGURE_OK!"=="0" set "CONFIGURE_STATE=Failed"
set "BUILD_STATE=Not run"
if "!BUILD_RAN!"=="1" set "BUILD_STATE=Succeeded"
if "!BUILD_OK!"=="0" set "BUILD_STATE=Failed"
set "TEST_STATE=Not run"
if "!TEST_RAN!"=="1" set "TEST_STATE=Passed"
if "!TEST_OK!"=="0" set "TEST_STATE=Failed"
set "SUMMARY_SUFFIX="
if defined CTEST_SUMMARY set "SUMMARY_SUFFIX= (!CTEST_SUMMARY!)"

echo.
echo ===== Gate result =====
echo   clang-cl version      : %CLANG_VERSION%
echo   Generator / toolchain : %TOOLCHAIN_DESC%
echo   Configure             : !CONFIGURE_STATE!
echo   Build                 : !BUILD_STATE!
echo   ctest                 : !TEST_STATE!!SUMMARY_SUFFIX!
if "!TEST_RAN!"=="1" if "!TEST_OK!"=="0" (
    for /f "usebackq delims=" %%L in (`findstr /C:"(Failed)" /C:"(Timeout)" /C:"(Not Run)" /C:"(Subprocess aborted)" "!TEST_LOG!"`) do echo     %%L
)
echo   New CBL warnings      : !CBL_DIAG!
echo   Diagnostic logs       :
echo     %CONFIG_LOG%
echo     %BUILD_LOG%
echo     %TEST_LOG%

if "!CONFIGURE_OK!"=="0" goto :gate_failed
if "!BUILD_OK!"=="0" goto :gate_failed
if "!TEST_OK!"=="0" goto :gate_failed
echo.
echo clang gate passed.
goto :done

:gate_failed
echo.
echo clang gate failed.
goto :fail

rem ===== Subroutine: scan one build log and count CBL, third-party, and other diagnostics =====
:ScanLog
set "SCAN_LOG=%~1"
if not exist "!SCAN_LOG!" exit /b 0
set "SCAN_CBL=0"
set "SCAN_THIRD=0"
set "SCAN_OTHER=0"
echo.
echo ===== Diagnostic details: !SCAN_LOG! =====
for /f "usebackq delims=" %%L in (`findstr /I /C:"error:" /C:"warning:" "!SCAN_LOG!"`) do (
    set "SCAN_LINE=%%L"
    echo(!SCAN_LINE! | findstr /I /C:"\_deps\" /C:"\Demo\glad\" >nul
    if not errorlevel 1 (
        set /a SCAN_THIRD+=1
    ) else (
        echo(!SCAN_LINE! | findstr /I /C:"\Cbl\" /C:"\Test\" /C:"\Bench\" /C:"\Demo\Host\" /C:"\Demo\src\" >nul
        if not errorlevel 1 (
            set /a SCAN_CBL+=1
            echo     !SCAN_LINE!
        ) else (
            set /a SCAN_OTHER+=1
        )
    )
)
set /a CBL_DIAG+=!SCAN_CBL!
set /a THIRD_DIAG+=!SCAN_THIRD!
set /a OTHER_DIAG+=!SCAN_OTHER!
if !SCAN_CBL! EQU 0 echo     0 new warnings
exit /b 0

:fail
popd
exit /b 1

:done
popd
exit /b 0
