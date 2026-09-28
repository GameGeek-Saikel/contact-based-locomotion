# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    注入 Visual Studio 工具链环境并驱动 CMake 配置、构建与测试。

.DESCRIPTION
    本机 C++ 工具链安装在 Visual Studio BuildTools 内、不在 PATH 上，
    因此先由 vcvars64.bat 导入环境，再调用 CMake。

    vcvars64.bat 按下列顺序查找：$env:CBL_VCVARS64（显式指定该文件的完整路径）→
    vswhere 枚举出的所有 Visual Studio 安装 → D:\Program\Microsoft Visual Studio 与
    %ProgramFiles%\Microsoft Visual Studio 两个回退目录。前面几步都不是本机专有的，
    换机器时优先设 $env:CBL_VCVARS64，不必改脚本。

.PARAMETER Action
    Configure / Build / Test / All / Clean。

.PARAMETER Preset
    CMake 配置预设名。

.PARAMETER SshGit
    受限网络下把第三方依赖地址切到 SSH（本机 HTTPS 到 GitHub 被重置）。

.EXAMPLE
    pwsh -File Scripts/build.ps1 -Action All -SshGit
#>
[CmdletBinding()]
param(
    [ValidateSet('Configure', 'Build', 'Test', 'All', 'Clean')]
    [string]$Action = 'All',

    [ValidateSet('dev', 'debug', 'release')]
    [string]$Preset = 'dev',

    [switch]$SshGit
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# 让 git 与 ssh 永不进入交互。
#
# 依赖由 FetchContent 在配置阶段拉取；一旦 git 索要凭据、或 ssh 索要主机密钥
# 确认与口令，它会停下来等人输入，而 CMake 会因此无限期挂住——表现为配置阶段
# 没有任何输出。设成非交互后，网络不通会立刻报错而不是卡住。
$env:GIT_TERMINAL_PROMPT = '0'
$env:GIT_SSH_COMMAND = 'ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=20'

# 传输速率低于 1 KB/s 持续 10 秒即中止。被拦截的连接能完成握手却不再有数据，
# 这道限制把「无限期挂住」变成「十秒后报错」。
$env:GIT_CONFIG_COUNT = '2'
$env:GIT_CONFIG_KEY_0 = 'http.lowSpeedLimit'
$env:GIT_CONFIG_VALUE_0 = '1000'
$env:GIT_CONFIG_KEY_1 = 'http.lowSpeedTime'
$env:GIT_CONFIG_VALUE_1 = '10'

# 受限网络下的提示。只在尚未配置、确实要联网拉取依赖时才打印，
# 否则每次构建都出现一句与当前操作无关的警告。
$PresetDir = Join-Path (Join-Path (Split-Path -Parent $PSScriptRoot) 'Build/out') $Preset
if ((-not $SshGit) -and (-not (Test-Path (Join-Path $PresetDir 'CMakeCache.txt'))))
{
    Write-Host '提示: 首次配置需要联网拉取依赖。若 GitHub 的 HTTPS 不可达，请加 -SshGit。'
}

function Find-VcVars64
{
    # 显式覆盖：$env:CBL_VCVARS64 指向 vcvars64.bat 时优先用它。
    # 下面枚举的安装位置都是回退：换机器或装在非默认目录时，不必改脚本。
    if ($env:CBL_VCVARS64)
    {
        if (-not (Test-Path -LiteralPath $env:CBL_VCVARS64))
        {
            throw "CBL_VCVARS64 指向的文件不存在：$env:CBL_VCVARS64"
        }
        return $env:CBL_VCVARS64
    }

    $Vswhere = Join-Path (@($env:ProgramFiles, [Environment]::GetFolderPath('ProgramFilesX86')) | Where-Object { $_ } | Select-Object -First 1) 'Microsoft Visual Studio\Installer\vswhere.exe'

    $Candidates = @()
    if (Test-Path $Vswhere)
    {
        $InstallPaths = & $Vswhere -all -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
        foreach ($InstallPath in $InstallPaths)
        {
            $Candidates += (Join-Path $InstallPath 'VC\Auxiliary\Build\vcvars64.bat')
        }
    }

    foreach ($Root in @('D:\Program\Microsoft Visual Studio', (Join-Path $env:ProgramFiles 'Microsoft Visual Studio')))
    {
        if (Test-Path $Root)
        {
            $Candidates += (Get-ChildItem -Path $Root -Filter 'vcvars64.bat' -Recurse -ErrorAction SilentlyContinue |
                Select-Object -ExpandProperty FullName)
        }
    }

    foreach ($Candidate in $Candidates)
    {
        if ($Candidate -and (Test-Path $Candidate))
        {
            return $Candidate
        }
    }
    return $null
}

function Import-VcVarsEnvironment([string]$InVcVars)
{
    $Lines = & cmd.exe /c "`"$InVcVars`" >nul 2>&1 && set"
    foreach ($Line in $Lines)
    {
        if ($Line -match '^(?<Name>[^=]+)=(?<Value>.*)$')
        {
            Set-Item -Path ('env:' + $Matches['Name']) -Value $Matches['Value']
        }
    }
}

function Test-HttpsReachable([string]$InUrl, [int]$InTimeoutMs)
{
    # 走一次真实的 HTTPS 请求。
    #
    # 只测 TCP 连通是不够的：被拦截的网络常常能完成三次握手，却在 TLS 或传输
    # 阶段停住——那正是 git 挂起的地方。HttpClient 的 Timeout 能真正按时间中断。
    $Handler = [System.Net.Http.HttpClientHandler]::new()
    $Client = [System.Net.Http.HttpClient]::new($Handler)
    $Client.Timeout = [TimeSpan]::FromMilliseconds($InTimeoutMs)
    try
    {
        $Response = $Client.GetAsync($InUrl).GetAwaiter().GetResult()
        return $Response.IsSuccessStatusCode
    }
    catch
    {
        return $false
    }
    finally
    {
        $Client.Dispose()
        $Handler.Dispose()
    }
}

$RepoRoot = Split-Path -Parent $PSScriptRoot
$BuildRoot = Join-Path $RepoRoot 'Build/out'

if ($Action -eq 'Clean')
{
    if (Test-Path $BuildRoot)
    {
        Remove-Item -Recurse -Force $BuildRoot
        Write-Host "已清除 $BuildRoot"
    }
    return
}

$VcVars = Find-VcVars64
if (-not $VcVars)
{
    throw '未找到 vcvars64.bat，请安装 Visual Studio BuildTools（含 C++ 生成工具）。'
}
Write-Host "工具链: $VcVars"
Import-VcVarsEnvironment $VcVars

$ExtraArgs = @()
if ($SshGit)
{
    $ExtraArgs += '-DCBL_GOOGLETEST_REPOSITORY=git@github.com:google/googletest.git'
    $ExtraArgs += '-DCBL_SDL3_REPOSITORY=git@github.com:libsdl-org/SDL.git'
    $ExtraArgs += '-DCBL_CGLTF_REPOSITORY=git@github.com:jkuhlmann/cgltf.git'
    $ExtraArgs += '-DCBL_GLM_REPOSITORY=git@github.com:g-truc/glm.git'
    $ExtraArgs += '-DCBL_STB_REPOSITORY=git@github.com:nothings/stb.git'
    $ExtraArgs += '-DCBL_IMGUI_REPOSITORY=git@github.com:ocornut/imgui.git'
    $ExtraArgs += '-DCBL_CNL_REPOSITORY=git@github.com:johnmcfarlane/cnl.git'
    $ExtraArgs += '-DCBL_XXHASH_REPOSITORY=git@github.com:Cyan4973/xxHash.git'
    $ExtraArgs += '-DCBL_GLAD_REPOSITORY=git@github.com:Dav1dde/glad.git'
}

Push-Location $RepoRoot
try
{
    if ($Action -in @('Configure', 'All'))
    {
        # 预检 GitHub 的 HTTPS 可达性。
        #
        # 不可达时 git 不会报错，而是停在 TCP 连接上无限期等待，表现为配置阶段
        # 毫无输出地卡住。这里先用 3 秒超时探一次，把「挂住」变成「立刻报错」。
        if (-not $SshGit -and -not (Test-HttpsReachable 'https://github.com' 5000))
        {
            throw '无法连接 github.com:443。本机 HTTPS 到 GitHub 不可达，请改用 -SshGit 通过 SSH 拉取依赖。'
        }

        Write-Host '===== CONFIGURE ====='

        # 依赖拉取串行化。
        #
        # FetchContent 会把每个依赖交给一个独立的子构建，而子构建又由 ninja 并行
        # 驱动。并发打开多个到 GitHub 的 SSH 连接会触发对端限流，表现为所有 clone
        # 都停在零字节上不动。把并行度压到 1 后依赖会逐个拉取。
        $PreviousParallel = $env:CMAKE_BUILD_PARALLEL_LEVEL
        $env:CMAKE_BUILD_PARALLEL_LEVEL = '1'
        try
        {
            & cmake --preset $Preset @ExtraArgs
            if ($LASTEXITCODE -ne 0) { throw 'CMake 配置失败。' }
        }
        finally
        {
            $env:CMAKE_BUILD_PARALLEL_LEVEL = $PreviousParallel
        }
    }

    if ($Action -in @('Build', 'All'))
    {
        Write-Host '===== BUILD ====='
        & cmake --build --preset $Preset
        if ($LASTEXITCODE -ne 0) { throw 'CMake 构建失败。' }
    }

    if ($Action -in @('Test', 'All'))
    {
        Write-Host '===== TEST ====='
        & ctest --preset $Preset
        if ($LASTEXITCODE -ne 0) { throw '测试失败。' }
    }
}
finally
{
    Pop-Location
}
