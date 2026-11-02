#!/usr/bin/env pwsh
# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    Demo 启动器；不带参数时显示菜单。
.DESCRIPTION
    一个二进制、三种模式，外加一个动画自检：
      Build\run-demo.ps1                     # 菜单
      Build\run-demo.ps1 -Mode animation     # 纯动画 Lab
      Build\run-demo.ps1 -Mode physics       # 纯物理 Lab（窗口）
      Build\run-demo.ps1 -Mode physics -Headless --frames 600
      Build\run-demo.ps1 -Check              # 动画自检：6 项探针 + 截图
    启动前会跑一次增量构建。
.EXAMPLE
    Build\run-demo.ps1 -Mode animation --monkey --seed 1
.EXAMPLE
    Build\run-demo.ps1 -Check -Quick
#>
[CmdletBinding()]
param(
    [ValidateSet('menu', 'integrated', 'animation', 'physics')]
    [string]$Mode = 'menu',

    [switch]$Headless,

    [switch]$Check,

    [switch]$Quick,

    [switch]$NoScreenshot,

    [int]$Frames = 600,

    [switch]$NoPause,

    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$AppArgs = @()
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# 双击时宿主是 Windows PowerShell 5.1；把活交给 PowerShell 7，共用当前控制台。
$PSNativeCommandUseErrorActionPreference = $false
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
$BuildDir = Join-Path $RepoRoot "Build/out/dev"
$Exe = Join-Path $BuildDir "Demo/CBLDemo.exe"

# ---- 动画自检 ------------------------------------------------------------
function Invoke-AnimationCheck
{
    $Cases = @(
        @{ Name = 'Motion Matching 冒烟'; Args = @('--mode','animation','--headless','--frames',"$Frames"); Marker = 'HEADLESS_OK'; Req = 'mmReady=1' },
        @{ Name = '状态机回退';           Args = @('--mode','animation','--headless','--no-mm','--frames',"$Frames"); Marker = 'HEADLESS_OK'; Req = 'mode=sm' },
        @{ Name = '8 向连续混合';         Args = @('--mode','animation','--headless','--native-8-probe','--frames',"$Frames"); Marker = 'NATIVE8_OK'; Req = $null },
        @{ Name = '转身探针';             Args = @('--mode','animation','--headless','--turn-probe','--frames',"$Frames"); Marker = 'TURN_PROBE_OK'; Req = $null }
    )
    if (-not $Quick)
    {
        $Cases += @{ Name = '过渡质量';     Args = @('--mode','animation','--headless','--transition-probe','--frames',"$Frames"); Marker = 'TRANSITION_OK'; Req = $null }
        $Cases += @{ Name = '猴子压力测试'; Args = @('--mode','animation','--headless','--monkey','--seed','1','--mm','--no-diagonal'); Marker = 'MONKEY_OK'; Req = $null }
    }

    $Results = @()
    foreach ($Case in $Cases)
    {
        Write-Host ("[ 运行 ] {0}" -f $Case.Name) -ForegroundColor Cyan
        $Output = (& $Exe @($Case.Args) 2>&1 | Out-String)
        $Code = $LASTEXITCODE
        $Ok = ($Code -eq 0) -and ($Output -match [regex]::Escape($Case.Marker))
        if ($Ok -and $Case.Req) { $Ok = $Output -match $Case.Req }
        $Detail = ($Output -split '\r?\n' | Where-Object { $_ -match '^(ANIM_HEADLESS|MONKEY_|NATIVE8|TURN_|TRANSITION_)' } | Select-Object -Last 1)
        if (-not $Detail)
        {
            $Detail = ($Output -split '\r?\n' | Where-Object { $_.Trim() } | Select-Object -Last 1)
        }
        $Results += [pscustomobject]@{ Name = $Case.Name; Ok = $Ok; Detail = [string]$Detail }
    }

    if (-not $NoScreenshot)
    {
        $Shot = Join-Path $BuildDir "anim-check.png"
        Write-Host "[ 运行 ] 渲染截图" -ForegroundColor Cyan
        & $Exe --mode animation --hidden --frames 90 --screenshot $Shot | Out-Null
        $Ok = (Test-Path -LiteralPath $Shot) -and ((Get-Item -LiteralPath $Shot).Length -gt 1024)
        $Results += [pscustomobject]@{ Name = "渲染截图"; Ok = $Ok; Detail = $Shot }
    }

    Write-Host ''
    Write-Host '===== 动画自检结果 =====' -ForegroundColor White
    foreach ($R in $Results)
    {
        $Tag = if ($R.Ok) { 'PASS' } else { 'FAIL' }
        $Color = if ($R.Ok) { 'Green' } else { 'Red' }
        Write-Host ("  {0}  {1,-18} {2}" -f $Tag, $R.Name, $R.Detail) -ForegroundColor $Color
    }
    $Failed = @($Results | Where-Object { -not $_.Ok })
    Write-Host ''
    if ($Failed.Count -gt 0)
    {
        Write-Host ("动画自检失败：{0}/{1} 项未通过。" -f $Failed.Count, $Results.Count) -ForegroundColor Red
        return 1
    }
    Write-Host ("动画自检通过：{0} 项全部正常。" -f $Results.Count) -ForegroundColor Green
    return 0
}

function Write-LauncherFooter
{
    if ($NoPause) { return }
    Write-Host "按任意键关闭窗口..." -ForegroundColor Yellow
    try { $null = $Host.UI.RawUI.ReadKey("NoEcho,IncludeKeyDown") } catch { }
}

# ---- 菜单 ----------------------------------------------------------------
if (($Mode -eq "menu") -and (-not $Check))
{
    Write-Host ""
    Write-Host "  CBL Demo 启动器" -ForegroundColor White
    Write-Host "  ----------------" -ForegroundColor DarkGray
    Write-Host "   [1] 集成 Demo       物理 + 动画 + 协同桥（默认）" -ForegroundColor Gray
    Write-Host "   [2] 纯动画 Lab      Motion Matching / 脚锁 / 地面重基" -ForegroundColor Gray
    Write-Host "   [3] 纯物理 Lab      可视化：胶囊代理 + 接触求解" -ForegroundColor Gray
    Write-Host "   [4] 纯物理 CLI      headless：固定脚本 + StateHash" -ForegroundColor Gray
    Write-Host "   [5] 动画自检        6 项探针 + 截图（不建窗口）" -ForegroundColor Gray
    Write-Host "   [q] 退出" -ForegroundColor Gray
    Write-Host ""
    $Choice = Read-Host "  请选择 [1]"
    if ([string]::IsNullOrWhiteSpace($Choice)) { $Choice = "1" }
    switch ($Choice.Trim())
    {
        "1" { $Mode = "integrated" }
        "2" { $Mode = "animation" }
        "3" { $Mode = "physics" }
        "4" { $Mode = "physics"; $Headless = $true }
        "5" { $Check = $true }
        "q" { exit 0 }
        "Q" { exit 0 }
        default
        {
            Write-Host "  无效选择：$Choice" -ForegroundColor Red
            exit 1
        }
    }
}

# ---- 构建（增量）---------------------------------------------------------
Write-Host "[ 构建 ] 增量构建" -ForegroundColor Cyan
& (Join-Path $ScriptRoot 'build.ps1') -Action Build -Preset dev
if (-not (Test-Path -LiteralPath $Exe))
{
    Write-Host "找不到 $Exe：确认预设启用了 CBL_BUILD_DEMO。" -ForegroundColor Red
    exit 1
}

if ($Check)
{
    $Code = Invoke-AnimationCheck
    Write-LauncherFooter
    exit $Code
}

# ---- 启动 ----------------------------------------------------------------
$Arguments = @("--mode", $Mode)
if ($Headless) { $Arguments += "--headless" }
if ($Mode -eq "integrated")
{
    $Arguments += "--mm"
    if (-not ($AppArgs -contains "--no-mm")) { $Arguments += "--camera-relative" }
}
$Arguments += $AppArgs

Push-Location $RepoRoot
try
{
    & $Exe @Arguments
    $Code = $LASTEXITCODE
}
finally
{
    Pop-Location
}

Write-LauncherFooter
exit $Code
