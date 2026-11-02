# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    仓库的单一开发者入口：配置 / 构建 / 测试 / 门禁 / 格式 / 源码模式 / 产物检查 / 动画自检 / 运行 Demo。
.DESCRIPTION
    这里只做分发：真正的构建逻辑在 build.ps1 / build-clang.ps1，启动逻辑在 run-demo.ps1。
    门禁脚本要打印诊断汇总并决定退出码，把它们搬进本文件只会让两处都需要维护。
.PARAMETER Task
    configure / build / test / all / gate / format / lint / artifacts / anim / clean / run。
.PARAMETER Preset
    CMake 预设，默认 dev。gate 用不到它。
.PARAMETER SshGit
    首次配置走 SSH 拉取依赖（HTTPS 被重置时用）。
.PARAMETER Fix
    format 任务原地格式化，而不是只检查。
.PARAMETER Mode
    run 任务选择 Demo 模式：integrated（默认）、animation、physics。
.PARAMETER Detached
    run 任务在后台启动（集成模式默认前台）。
.EXAMPLE
    pwsh -NoProfile -File Build/cbl.ps1 -Task all
    pwsh -NoProfile -File Build/cbl.ps1 -Task anim
    pwsh -NoProfile -File Build/cbl.ps1 -Task run -Mode physics -Headless --frames 600
#>
[CmdletBinding()]
param(
    [ValidateSet('configure', 'build', 'test', 'all', 'gate', 'format', 'lint', 'artifacts', 'anim', 'clean', 'run')]
    [string]$Task = 'all',

    [ValidateSet('dev', 'debug', 'release')]
    [string]$Preset = 'dev',

    [switch]$SshGit,

    [switch]$Fix,

    [ValidateSet('integrated', 'animation', 'physics')]
    [string]$Mode = 'integrated',

    [switch]$Headless,

    [switch]$Detached,

    [switch]$NoPause,

    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$AppArgs = @()
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# 原生工具（cmake / git / clang-format / ctest）把进度与告警写到 stderr。PS 7.3+ 在
# $ErrorActionPreference='Stop' 下会把它们当成错误提前中断，这里显式关掉。
$PSNativeCommandUseErrorActionPreference = $false

# 双击 .ps1 时由 Windows PowerShell 5.1 启动，这个版本改不了。入口处把自己交给 PowerShell 7
# 重新执行：子进程共用当前控制台，输出照常可见，退出码原样传回。没有 pwsh 时退回 5.1。
if ($PSVersionTable.PSEdition -ne 'Core')
{
    $Pwsh = Get-Command pwsh -ErrorAction SilentlyContinue
    if ($null -ne $Pwsh)
    {
        $Forward = @{}
        foreach ($Name in $PSBoundParameters.Keys)
        {
            if ($Name -eq 'AppArgs') { continue }
            $Forward[$Name] = $PSBoundParameters[$Name]
        }
        & $Pwsh.Source -NoProfile -File $PSCommandPath @Forward @AppArgs
        exit $LASTEXITCODE
    }
}

$ScriptRoot = $PSScriptRoot
$RepoRoot = Split-Path -Parent $ScriptRoot

function Invoke-Step([string]$InScript, [hashtable]$InParameters)
{
    $Path = Join-Path $ScriptRoot $InScript
    if (-not (Test-Path -LiteralPath $Path))
    {
        throw ('缺少脚本：' + $Path + '。仓库布局被改动时请同步本文件的任务表。')
    }
    # 复位退出码：$LASTEXITCODE 是跨进程的粘性变量，上一轮的非零值会被误当成本轮结果。
    $global:LASTEXITCODE = 0
    & $Path @InParameters
    $Code = 0
    if (Get-Variable -Name LASTEXITCODE -ErrorAction SilentlyContinue)
    {
        $Code = [int]$LASTEXITCODE
    }
    if ($Code -ne 0)
    {
        exit $Code
    }
}

<#
.SYNOPSIS
    确认构建产物没有被提交进仓库。
.DESCRIPTION
    仓库里出现 .exe/.dll/.lib/.obj/.pdb 等即失败；Build/out 被跟踪同样失败。
    CI 的 artifacts 作业执行同一判定。
#>
function Invoke-ArtifactCheck
{
    $Tracked = git -c safe.directory=$RepoRoot ls-files
    $Offenders = $Tracked | Where-Object { $_ -match '\.(exe|dll|lib|obj|o|pdb|ilk|exp|so|dylib|a|ipdb|iobj)$' }
    $BuildOut = $Tracked | Where-Object { $_ -like 'Build/out/*' }
    if ($Offenders)
    {
        Write-Host '构建产物被提交进仓库（应只存在于 Build/out）：' -ForegroundColor Red
        $Offenders | ForEach-Object { Write-Host ('  ' + $_) }
        exit 1
    }
    if ($BuildOut)
    {
        Write-Host 'Build/out 下有文件被跟踪：' -ForegroundColor Red
        $BuildOut | Select-Object -First 20 | ForEach-Object { Write-Host ('  ' + $_) }
        exit 1
    }
    Write-Host 'OK：仓库内没有构建产物。' -ForegroundColor Green
}

<#
.SYNOPSIS
    构建并启动 Demo（单一二进制，模式由 --mode 选择）。
#>
function Invoke-Run
{
    $BuildDir = Join-Path $RepoRoot "Build/out/$Preset"
    if (-not (Test-Path -LiteralPath (Join-Path $BuildDir 'CMakeCache.txt')))
    {
        throw ("预设 {0} 尚未配置。先执行： pwsh -File Build/cbl.ps1 -Task all -Preset {0}" -f $Preset)
    }

    Invoke-Step 'build.ps1' @{ Action = 'Build'; Preset = $Preset }

    $Exe = Join-Path $BuildDir 'Demo/CBLDemo.exe'
    if (-not (Test-Path -LiteralPath $Exe))
    {
        throw ("找不到 {0}。检查该预设缓存里的 CBL_BUILD_DEMO 是否为 ON。" -f $Exe)
    }

    $Arguments = @('--mode', $Mode)
    if ($Headless)
    {
        $Arguments += '--headless'
    }
    if ($Mode -eq 'integrated')
    {
        $Arguments += '--mm'
        if (-not ($AppArgs -contains '--no-mm'))
        {
            $Arguments += '--camera-relative'
        }
    }
    $Arguments += $AppArgs

    # 工作目录固定在仓库根：运行期产物不落在调用者所在目录。
    Push-Location $RepoRoot
    try
    {
        if ($Detached)
        {
            Start-Process -FilePath $Exe -ArgumentList $Arguments -WorkingDirectory $RepoRoot
            return
        }
        & $Exe @Arguments
        $Code = 0
        if (Get-Variable -Name LASTEXITCODE -ErrorAction SilentlyContinue)
        {
            $Code = [int]$LASTEXITCODE
        }
        if ($Code -ne 0)
        {
            exit $Code
        }
    }
    finally
    {
        Pop-Location
    }
}

$BuildAction = @{ configure = 'Configure'; build = 'Build'; test = 'Test'; all = 'All'; clean = 'Clean' }

switch ($Task)
{
    { $_ -in @('configure', 'build', 'test', 'all', 'clean') }
    {
        $Parameters = @{ Action = $BuildAction[$Task]; Preset = $Preset }
        if ($SshGit)
        {
            $Parameters['SshGit'] = $true
        }
        Invoke-Step 'build.ps1' $Parameters
        break
    }
    'gate'
    {
        Invoke-Step 'build-clang.ps1' @{ Action = 'All' }
        break
    }
    'format'
    {
        $Parameters = @{}
        if ($Fix)
        {
            $Parameters['Fix'] = $true
        }
        Invoke-Step 'format-check.ps1' $Parameters
        break
    }
    'lint'
    {
        Invoke-Step 'lint-source-patterns.ps1' @{}
        break
    }
    'anim'
    {
        Invoke-Step 'run-demo.ps1' @{ Check = $true; NoPause = $true }
        break
    }
    'artifacts'
    {
        Invoke-ArtifactCheck
        break
    }
    'run'
    {
        Invoke-Run
        break
    }
}

# 双击启动（无参数）时停在结束处，避免报错信息随窗口一起消失。
if (-not $NoPause -and $PSBoundParameters.Count -eq 0)
{
    Write-Host "按任意键关闭窗口..." -ForegroundColor Yellow
    try { $null = $Host.UI.RawUI.ReadKey('NoEcho,IncludeKeyDown') } catch { }
}
