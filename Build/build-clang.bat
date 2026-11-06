@echo off
chcp 65001 >nul
rem 先记下脚本目录：shift 会把 %0 也移走，之后再读 %~dp0 会变成参数路径。
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file build-clang.bat
rem @brief 用 LLVM clang-cl 复跑与 CI 同口径的 GNU 严格告警门禁（本地双编译器门禁的 clang 一侧）。
rem
rem 本机 C++ 工具链在 Visual Studio BuildTools 内、不在 PATH 上，先由 vcvars64.bat 导入环境，
rem 再驱动 CMake——与兄弟脚本 Build/build.bat（MSVC 门禁）同一条路子。
rem
rem 分工：
rem   * Build/build.bat       MSVC 门禁：/W4 /WX，跑全部测试。
rem   * Build/build-clang.bat clang 门禁：clang-cl + GNU 风格严格集，覆盖 Cbl/、Test/、Benchmarks/、Demo/。
rem
rem 两个必须记住的 clang-cl 细节：
rem   1. clang-cl 的 -Wall 会被驱动映射成 -Weverything（等价 /Wall），不是 GNU -Wall；
rem      这里用 -Xclang -Wall 把 GNU -Wall 直接交给 cc1。
rem   2. -Werror 不能写进 CMAKE_C_FLAGS：CMake 的编译器特性探测会把它当成失败；
rem      -Werror 由 CBL_WARNINGS_AS_ERRORS=ON 逐目标追加 /WX。
rem
rem 用法：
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
echo 未知参数：%~1
echo 用法：build-clang.bat [-ClangRoot PATH] [-Action Configure^|Build^|Test^|All] [-BuildDir PATH]
exit /b 2
:parsed

if /i "%ACTION%"=="configure" set "ACTION=Configure"
if /i "%ACTION%"=="build" set "ACTION=Build"
if /i "%ACTION%"=="test" set "ACTION=Test"
if /i "%ACTION%"=="all" set "ACTION=All"
if /i not "%ACTION%"=="Configure" if /i not "%ACTION%"=="Build" if /i not "%ACTION%"=="Test" if /i not "%ACTION%"=="All" (
    echo 未知的 Action：%ACTION%
    exit /b 2
)

pushd "%SCRIPT_DIR%.." >nul
if errorlevel 1 (
    echo 无法进入仓库根目录。
    exit /b 1
)
set "REPO=%CD%"

rem ===== clang 根目录 =====
if not defined CLANG_ROOT set "CLANG_ROOT=%CBL_CLANG_ROOT%"
if not defined CLANG_ROOT set "CLANG_ROOT=D:\Program\LLVM"
if not exist "%CLANG_ROOT%" (
    echo clang 根目录不存在：%CLANG_ROOT%。用 -ClangRoot 或环境变量 CBL_CLANG_ROOT 指定 LLVM 安装目录。
    goto :fail
)
set "CLANG_EXE=%CLANG_ROOT%\bin\clang-cl.exe"
if not exist "%CLANG_EXE%" (
    echo 未找到 %CLANG_EXE%。请确认 -ClangRoot 指向 LLVM 安装根目录。
    goto :fail
)
rem CMake 的 -D 参数用正斜杠更稳妥（反斜杠会被当成转义）。
set "CLANG_EXE_ARG=%CLANG_EXE:\=/%"

rem ===== 构建目录 =====
echo %BUILD_DIR% | findstr /R "^[A-Za-z]:" >nul
if errorlevel 1 (
    set "BUILD_DIR_FULL=%REPO%\%BUILD_DIR%"
) else (
    set "BUILD_DIR_FULL=%BUILD_DIR%"
)

rem ===== Visual Studio 环境 =====
call "%SCRIPT_DIR%lib\CblToolchain.bat" :SetGitNonInteractive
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
where cmake >nul 2>&1
if errorlevel 1 (
    echo 导入 Visual Studio 环境后仍找不到 cmake，请确认 BuildTools 含 CMake 组件。
    goto :fail
)

rem VS 安装根：...\<VS>\VC\Auxiliary\Build\vcvars64.bat 往上四层。
for %%A in ("%CBL_VCVARS%") do set "VC_BUILD_DIR=%%~dpA"
pushd "%VC_BUILD_DIR%..\..\.." >nul
if errorlevel 1 (
    echo 无法定位 Visual Studio 安装根：%CBL_VCVARS%
    goto :fail
)
set "VS_ROOT=%CD%"
popd

set "CLANG_VERSION="
for /f "delims=" %%V in ('"!CLANG_EXE!" --version 2^>^&1') do if not defined CLANG_VERSION set "CLANG_VERSION=%%V"

rem ===== 生成器 / 工具链选择 =====
rem 首选：VS 自带 ClangCL 工具集（该组件把 clang-cl.exe 放到 VC\Tools\Llvm 下）。
rem 回退（本机即此路）：Ninja + 显式指定 clang-cl。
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
    set "TOOLCHAIN_DESC=Visual Studio 生成器 + -T ClangCL（VS 捆绑 clang-cl：!VS_CLANGCL!）"
    goto :toolchain_ready
)
set "NINJA="
for /f "delims=" %%N in ('where ninja 2^>nul') do if not defined NINJA set "NINJA=%%N"
if not defined NINJA if exist "%VS_ROOT%\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja\ninja.exe" set "NINJA=%VS_ROOT%\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja\ninja.exe"
if not defined NINJA (
    echo 未找到 ninja.exe（PATH 与 VS 自带位置都没有）。请安装 Ninja，或用 VS 安装器补装 ClangCL 工具集。
    goto :fail
)
set "NINJA_ARG=!NINJA:\=/!"
rem 路径含空格（例如 Microsoft Visual Studio）：每个 -D 参数必须单独加引号，
rem 否则展开到命令行时会从空格处被拆成多个参数，CMake 只拿到半截路径。
set GEN_ARGS=-G Ninja "-DCMAKE_MAKE_PROGRAM=!NINJA_ARG!" "-DCMAKE_C_COMPILER=!CLANG_EXE_ARG!" "-DCMAKE_CXX_COMPILER=!CLANG_EXE_ARG!"
if defined VS_CLANGCL (
    set "TOOLCHAIN_DESC=Ninja + 显式 clang-cl（VS ClangCL 已装，但 VS 主版本无法映射成 CMake 生成器名）"
) else (
    set "TOOLCHAIN_DESC=Ninja + 显式 clang-cl（VS 未安装 ClangCL 工具集，-T ClangCL 不可用）"
)
:toolchain_ready

rem ===== 与 CI / GCC 同口径的 GNU 严格告警集 =====
rem -Xclang -Wall 见文件头；-Wtype-limits 是 GCC 拼写，clang 映射成 -Wtautological-type-limit-compare，
rem 必须单列：-Wtautological-compare 与 GNU -Wall / -Wextra 都不会打开它。
set "STRICT_FLAGS=-Xclang -Wall -Wextra -Wpedantic -Wunused-const-variable -Wignored-attributes -Wattributes -Wtautological-compare -Wtype-limits"

echo 仓库根：      %REPO%
echo clang-cl：    %CLANG_EXE%
echo clang 版本：  %CLANG_VERSION%
echo 生成器：      %TOOLCHAIN_DESC%
echo 构建目录：    %BUILD_DIR_FULL%
echo 严格告警集：  %STRICT_FLAGS%
echo -Werror 等价：CBL_WARNINGS_AS_ERRORS=ON ⇒ CBL 目标追加 /WX（clang-cl 的 /WX 即 -Werror）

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
echo 提示: 首次配置需要联网拉取 GoogleTest 与 Demo 依赖（SDL3、glm、cgltf、stb、ImGui）。若 HTTPS 到 GitHub 不可达，先用 MSVC 侧依赖缓存或改走 SSH。
set "CBL_HTTPS_URL=https://github.com"
set "CBL_HTTPS_TIMEOUT=5"
call "%SCRIPT_DIR%lib\CblToolchain.bat" :TestHttpsReachable
if "!CBL_HTTPS_REACHABLE!"=="0" (
    echo 无法连接 github.com:443。本机 HTTPS 到 GitHub 不可达，而 clang 构建目录首次配置需要拉取依赖。
    call "%SCRIPT_DIR%lib\CblToolchain.bat" :WriteScriptFailure "网络预检"
    goto :fail
)
:configure_now
set "CONFIGURE_RAN=1"
echo.
echo ===== CONFIGURE（clang）=====
cmake -S "%REPO%" -B "%BUILD_DIR_FULL%" !GEN_ARGS! -DCMAKE_BUILD_TYPE=RelWithDebInfo "-DCMAKE_C_FLAGS=!STRICT_FLAGS!" "-DCMAKE_CXX_FLAGS=!STRICT_FLAGS!" -DCBL_BUILD_DEMO=ON -DCBL_BUILD_TESTS=ON -DCBL_BUILD_BENCH=ON -DCBL_WARNINGS_AS_ERRORS=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON > "!CONFIG_LOG!" 2>&1
set "CONFIGURE_EXIT=!ERRORLEVEL!"
type "!CONFIG_LOG!"
if not "!CONFIGURE_EXIT!"=="0" (
    set "CONFIGURE_OK=0"
    echo CMake 配置失败（exit=!CONFIGURE_EXIT!）。
) else (
    echo CMake 配置成功。
)
:after_configure

if /i "!ACTION!"=="Build" goto :do_build
if /i "!ACTION!"=="All" goto :do_build
goto :after_build

:do_build
if "!CONFIGURE_OK!"=="0" (
    set "BUILD_OK=0"
    echo 跳过 BUILD：配置未成功。
) else (
    set "BUILD_RAN=1"
    echo.
    echo ===== BUILD（clang）=====
    cmake --build "%BUILD_DIR_FULL%" !BUILD_CONFIG_ARGS! > "!BUILD_LOG!" 2>&1
    set "BUILD_EXIT=!ERRORLEVEL!"
    type "!BUILD_LOG!"
    if not "!BUILD_EXIT!"=="0" (
        set "BUILD_OK=0"
        echo CMake 构建失败（exit=!BUILD_EXIT!）。
    ) else (
        echo CMake 构建成功。
    )
)
:after_build

if /i "!ACTION!"=="Test" goto :do_test
if /i "!ACTION!"=="All" goto :do_test
goto :after_test

:do_test
if "!BUILD_OK!"=="0" (
    set "TEST_OK=0"
    echo 跳过 TEST：构建未成功。
) else (
    where ctest >nul 2>&1
    if errorlevel 1 (
        set "TEST_OK=0"
        echo 找不到 ctest：请确认 BuildTools 含 CMake 组件。
    ) else (
        set "TEST_RAN=1"
        echo.
        echo ===== TEST（clang）=====
        ctest --test-dir "!BUILD_DIR_FULL!" --output-on-failure !TEST_CONFIG_ARGS! > "!TEST_LOG!" 2>&1
        set "TEST_EXIT=!ERRORLEVEL!"
        type "!TEST_LOG!"
        if not "!TEST_EXIT!"=="0" (
            set "TEST_OK=0"
            echo ctest 失败（exit=!TEST_EXIT!）。
        ) else (
            echo ctest 通过。
        )
    )
)
:after_test

rem ===== 诊断汇总 =====
rem 只扫描本次真正跑过的阶段日志，避免把上一次构建的旧日志当成这次的证据。
if "!CONFIGURE_RAN!"=="1" call :ScanLog "!CONFIG_LOG!"
if "!BUILD_RAN!"=="1" call :ScanLog "!BUILD_LOG!"

echo.
echo ===== CLANG 门禁诊断汇总（本次 clang 构建）=====
echo   CBL 目标（Cbl/、Test/、Benchmarks/、Demo/）新发现告警/错误：!CBL_DIAG! 条
echo   第三方 / 生成代码：!THIRD_DIAG! 条（仅信息，不计入门禁判定）
if not "!OTHER_DIAG!"=="0" echo   其他（链接器 / CMake）：!OTHER_DIAG! 条

if "!TEST_RAN!"=="1" if exist "!TEST_LOG!" (
    for /f "usebackq delims=" %%L in (`findstr /I /C:"tests passed" /C:"tests failed" "!TEST_LOG!"`) do set "CTEST_SUMMARY=%%L"
)

set "CONFIGURE_STATE=未运行"
if "!CONFIGURE_RAN!"=="1" set "CONFIGURE_STATE=成功"
if "!CONFIGURE_OK!"=="0" set "CONFIGURE_STATE=失败"
set "BUILD_STATE=未运行"
if "!BUILD_RAN!"=="1" set "BUILD_STATE=成功"
if "!BUILD_OK!"=="0" set "BUILD_STATE=失败"
set "TEST_STATE=未运行"
if "!TEST_RAN!"=="1" set "TEST_STATE=通过"
if "!TEST_OK!"=="0" set "TEST_STATE=失败"
set "SUMMARY_SUFFIX="
if defined CTEST_SUMMARY set "SUMMARY_SUFFIX=（!CTEST_SUMMARY!）"

echo.
echo ===== 门禁结果 =====
echo   clang-cl 版本   : %CLANG_VERSION%
echo   生成器 / 工具链 : %TOOLCHAIN_DESC%
echo   配置            : !CONFIGURE_STATE!
echo   构建            : !BUILD_STATE!
echo   ctest           : !TEST_STATE!!SUMMARY_SUFFIX!
if "!TEST_RAN!"=="1" if "!TEST_OK!"=="0" (
    for /f "usebackq delims=" %%L in (`findstr /C:"(Failed)" /C:"(Timeout)" /C:"(Not Run)" /C:"(Subprocess aborted)" "!TEST_LOG!"`) do echo     %%L
)
echo   CBL 新告警       : !CBL_DIAG! 条
echo   诊断日志         :
echo     %CONFIG_LOG%
echo     %BUILD_LOG%
echo     %TEST_LOG%

if "!CONFIGURE_OK!"=="0" goto :gate_failed
if "!BUILD_OK!"=="0" goto :gate_failed
if "!TEST_OK!"=="0" goto :gate_failed
echo.
echo clang 门禁通过。
goto :done

:gate_failed
echo.
echo clang 门禁失败。
goto :fail

rem ===== 子过程：扫描一份构建日志，统计 CBL / 第三方 / 其他诊断 =====
:ScanLog
set "SCAN_LOG=%~1"
if not exist "!SCAN_LOG!" exit /b 0
set "SCAN_CBL=0"
set "SCAN_THIRD=0"
set "SCAN_OTHER=0"
echo.
echo ===== 诊断明细：!SCAN_LOG! =====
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
if !SCAN_CBL! EQU 0 echo     （0 条新告警）
exit /b 0

:fail
popd
exit /b 1

:done
popd
exit /b 0
