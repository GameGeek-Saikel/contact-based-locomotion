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
    pwsh -File Build/build.ps1 -Action All -SshGit
#>
[CmdletBinding()]
param(
    [ValidateSet('Configure', 'Build', 'Test', 'All', 'Clean')]
    [string]$Action = 'All',

    [ValidateSet('dev', 'debug', 'release')]
    [string]$Preset = 'dev',

    [switch]$SshGit,

    # 双击启动时默认等待按键，避免错误信息随窗口消失；脚本化调用请带此开关。
    [switch]$NoPause
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# 双击 .ps1 时由 Windows PowerShell 5.1 启动，这个版本改不了。与其维护两套兼容代码，
# 不如在入口处把自己交给 PowerShell 7 重新执行：子进程共用当前控制台，输出照常可见，
# 退出码原样传回。没有装 pwsh 时退回 5.1 继续执行（脚本本身仍然兼容）。
if ($PSVersionTable.PSEdition -ne 'Core')
{
    $Pwsh = Get-Command pwsh -ErrorAction SilentlyContinue
    if ($null -ne $Pwsh)
    {
        $Forward = @{}
        foreach ($Name in $PSBoundParameters.Keys)
        {
            
            $Forward[$Name] = $PSBoundParameters[$Name]
        }
        & $Pwsh.Source -NoProfile -File $PSCommandPath @Forward
        exit $LASTEXITCODE
    }
    Write-Host '未找到 pwsh（PowerShell 7），本次用 Windows PowerShell 5.1 继续执行。' -ForegroundColor Yellow
}


# 原生工具（cmake / git / clang-format / ctest）把进度与告警写到 stderr。PS 7.3+ 在
# $ErrorActionPreference='Stop' 下会把它们当成错误提前中断，这里显式关掉。
$PSNativeCommandUseErrorActionPreference = $false

# 工具链解析、git 非交互与网络预检与 Build/build-clang.ps1 共用同一份实现：
# 两道门禁的差别应当只有"用哪个编译器、开哪组告警"。
. (Join-Path $PSScriptRoot 'lib/CblToolchain.ps1')
Set-GitNonInteractive

# 受限网络下的提示。只在尚未配置、确实要联网拉取依赖时才打印，
# 否则每次构建都出现一句与当前操作无关的警告。
$RepoRoot = Get-RepoRoot $PSScriptRoot
$PresetDir = Get-PresetBuildDir $RepoRoot $Preset
if ((-not $SshGit) -and (-not (Test-Path (Join-Path $PresetDir 'CMakeCache.txt'))))
{
    Write-Host '提示: 首次配置需要联网拉取依赖。若 GitHub 的 HTTPS 不可达，请加 -SshGit。'
}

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

[void](Import-VisualStudioEnvironment)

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

# 双击启动时（没有绑定任何参数）窗口会在脚本结束后立刻关闭，错误信息一闪而过。
# 带上 -NoPause 或在命令行里传参即可跳过，自动化调用不受影响。
if (-not $NoPause -and $PSBoundParameters.Count -eq 0)
{
    Write-Host "按任意键关闭窗口..." -ForegroundColor Yellow
    try { $null = $Host.UI.RawUI.ReadKey('NoEcho,IncludeKeyDown') } catch { }
}
