@echo off
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file CblToolchain.bat
rem @brief 批处理层共享：git 非交互、Visual Studio 环境与网络预检。
rem
rem 用法：call "%~dp0lib\CblToolchain.bat" :函数名 参数
rem 例程不写 setlocal：它设置的变量必须留在调用方的作用域里，调用方负责作用域边界。
rem 变量一律用 set "NAME=VALUE" 形式，避免路径里的空格与特殊字符被拆开。

if "%~1"=="" exit /b 0
goto %~1

:SetGitNonInteractive
rem 依赖由 FetchContent 在配置阶段拉取。git 一旦索要凭据、或 ssh 索要主机密钥确认与口令，
rem 会停下来等人输入，CMake 随之无限期挂住——表现为配置阶段毫无输出。
rem 设成非交互后，网络不通会立刻报错而不是卡住。
set "GIT_TERMINAL_PROMPT=0"
set "GIT_SSH_COMMAND=ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=20"
rem 传输速率低于 1 KB/s 持续 10 秒即中止：被拦截的连接能完成握手却不再有数据。
set "GIT_CONFIG_COUNT=2"
set "GIT_CONFIG_KEY_0=http.lowSpeedLimit"
set "GIT_CONFIG_VALUE_0=1000"
set "GIT_CONFIG_KEY_1=http.lowSpeedTime"
set "GIT_CONFIG_VALUE_1=10"
exit /b 0

:FindVcVars64
rem 定位 vcvars64.bat：CBL_VCVARS64 显式指定 → vswhere 枚举 Visual Studio 安装 →
rem %ProgramFiles%\Microsoft Visual Studio 与 D:\Program\Microsoft Visual Studio 两个回退根。
rem 输出：CBL_VCVARS 与 CBL_VCVARS_ERROR；返回 0 表示找到。
set "CBL_VCVARS="
set "CBL_VCVARS_ERROR="
if defined CBL_VCVARS64 (
    if exist "%CBL_VCVARS64%" (
        set "CBL_VCVARS=%CBL_VCVARS64%"
        exit /b 0
    )
    set "CBL_VCVARS_ERROR=CBL_VCVARS64 指向的文件不存在：%CBL_VCVARS64%"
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
rem 把 vcvars64.bat 导出的环境变量灌进当前批处理进程。
rem 做法与常见工具链脚本一致：`cmd /c "vcvars64.bat >nul && set"` 读出全部变量，逐行 set 回去。
rem 输出：CBL_VCVARS_OK=1/0。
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
rem 输入：CBL_HTTPS_URL、CBL_HTTPS_TIMEOUT（秒）。输出：CBL_HTTPS_REACHABLE=1/0。
rem 用 curl.exe 做一次真实 HEAD：只测 TCP 连通不够，被拦截的网络常常能完成三次握手，
rem 却在 TLS 或传输阶段停住——那正是 git 挂起的地方。没有 curl 时记为 1：无法判定，
rem 交给后续 git 自己报错，而不是在这里误判为不可达。
set "CBL_HTTPS_REACHABLE=1"
where curl.exe >nul 2>&1
if errorlevel 1 exit /b 0
curl.exe -s -I -m %CBL_HTTPS_TIMEOUT% "%CBL_HTTPS_URL%" -o nul >nul 2>&1
if errorlevel 1 set "CBL_HTTPS_REACHABLE=0"
exit /b 0

:WriteScriptFailure
rem 输入：失败环节的中文名称。统一成一句可操作的提示。
echo.
echo ---- %~1 失败 ----
echo 排查顺序：工具链（vcvars/LLVM）→ 网络（首次配置需拉取依赖）→ 构建日志。
exit /b 0
