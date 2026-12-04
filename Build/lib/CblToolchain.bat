@echo off
rem CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file CblToolchain.bat
rem @brief Shared batch-layer routines: non-interactive git, Visual Studio environment, and network prechecks.
rem
rem Usage: call "%~dp0lib\CblToolchain.bat" :RoutineName arguments
rem Routines do not call setlocal: variables they set must stay in the caller's scope, so the caller owns scope boundaries.
rem Always use set "NAME=VALUE" so spaces and special characters in paths are not split.

if "%~1"=="" exit /b 0
goto %~1

:SetGitNonInteractive
rem FetchContent downloads dependencies during configure. If git asks for credentials, or ssh asks for host-key
rem confirmation or a passphrase, it stops for input and CMake hangs indefinitely with no output.
rem Non-interactive mode makes an unreachable network fail fast instead of hanging.
set "GIT_TERMINAL_PROMPT=0"
set "GIT_SSH_COMMAND=ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=20"
rem Abort when throughput stays below 1 KB/s for 10 seconds: blocked connections finish the handshake but send no data.
set "GIT_CONFIG_COUNT=2"
set "GIT_CONFIG_KEY_0=http.lowSpeedLimit"
set "GIT_CONFIG_VALUE_0=1000"
set "GIT_CONFIG_KEY_1=http.lowSpeedTime"
set "GIT_CONFIG_VALUE_1=10"
exit /b 0

:FindVcVars64
rem Locate vcvars64.bat: an explicit CBL_VCVARS64, then vswhere enumeration of Visual Studio installs, then
rem two fallback roots, %ProgramFiles%\Microsoft Visual Studio and D:\Program\Microsoft Visual Studio.
rem Output: CBL_VCVARS and CBL_VCVARS_ERROR. Returns 0 when found.
set "CBL_VCVARS="
set "CBL_VCVARS_ERROR="
if defined CBL_VCVARS64 (
    if exist "%CBL_VCVARS64%" (
        set "CBL_VCVARS=%CBL_VCVARS64%"
        exit /b 0
    )
    set "CBL_VCVARS_ERROR=CBL_VCVARS64 points to a missing file: %CBL_VCVARS64%"
    exit /b 1
)
set "CBL_VSWHERE=%ProgramFiles%\Microsoft Visual Studio\Installer\vswhere.exe"
if exist "%CBL_VSWHERE%" (
    for /f "usebackq delims=" %%P in (`"%CBL_VSWHERE%" -all -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        if exist "%%P\VC\Auxiliary\Build\vcvars64.bat" (
            set "CBL_VCVARS=%%P\VC\Auxiliary\Build\vcvars64.bat"
            exit /b 0
        )
    )
)
for %%R in ("%ProgramFiles%\Microsoft Visual Studio" "D:\Program\Microsoft Visual Studio") do (
    if exist "%%~R" (
        for /f "usebackq delims=" %%F in (`dir /s /b "%%~R\vcvars64.bat" 2^>nul`) do (
            if not defined CBL_VCVARS set "CBL_VCVARS=%%F"
        )
    )
)
if defined CBL_VCVARS exit /b 0
exit /b 1

:ImportVcVarsEnvironment
rem Import the environment variables exported by vcvars64.bat into the current batch process.
rem Same approach as common toolchain scripts: read every variable from `cmd /c "vcvars64.bat >nul && set"` and set each one back.
rem Output: CBL_VCVARS_OK=1/0.
if not defined CBL_VCVARS (
    set "CBL_VCVARS_OK=0"
    exit /b 1
)
set "CBL_VCVARS_LINES=0"
for /f "usebackq delims=" %%L in (`cmd /c ""%CBL_VCVARS%" >nul 2>&1 && set"`) do (
    set "%%L"
    set /a CBL_VCVARS_LINES+=1
)
set "CBL_VCVARS_OK=1"
if %CBL_VCVARS_LINES% LSS 10 (
    set "CBL_VCVARS_OK=0"
    exit /b 1
)
exit /b 0

:TestHttpsReachable
rem Input: CBL_HTTPS_URL and CBL_HTTPS_TIMEOUT (seconds). Output: CBL_HTTPS_REACHABLE=1/0.
rem Use curl.exe for a real HEAD request: a TCP check is not enough, because blocked networks often complete the handshake
rem and then stall in TLS or the transfer stage, which is exactly where git hangs. Without curl, report 1 because
rem reachability is unknown; let the following git call report the error instead of failing here.
set "CBL_HTTPS_REACHABLE=1"
where curl.exe >nul 2>&1
if errorlevel 1 exit /b 0
curl.exe -s -I -m %CBL_HTTPS_TIMEOUT% "%CBL_HTTPS_URL%" -o nul >nul 2>&1
if errorlevel 1 set "CBL_HTTPS_REACHABLE=0"
exit /b 0

:WriteScriptFailure
rem Input: name of the failing stage. Prints one actionable hint.
echo.
echo ---- %~1 failed ----
echo Check in this order: toolchain (vcvars/LLVM), network (the first configure downloads dependencies), build logs.
exit /b 0
