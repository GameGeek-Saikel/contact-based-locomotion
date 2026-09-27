# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    对仓库里的 C++ 源码执行 clang-format 门禁（手册 2.9）。

.DESCRIPTION
    格式化的权威配置是仓库根目录的 .clang-format；基准可执行文件固定为 PyPI 的
    clang-format 22.1.0（LLVM 官方预编译二进制以 wheel 形式分发，因此版本可精确 pin）。

    为什么不用 IDE 内置副本：不同 clang-format 版本会给出不同排版结果，门禁的基准必须唯一。
    因此本脚本只从 PATH 与 pip 安装位置查找，找不到就报错并给出安装命令。

    默认只检查不改动；加 -Fix 才就地格式化。

.PARAMETER ClangFormat
    clang-format 可执行文件路径；省略时依次找 PATH 与 pip 安装位置。

.PARAMETER Fix
    就地格式化，而不是只做检查。

.PARAMETER AllowAnyVersion
    允许非 22.x 的 clang-format（仅用于临时排查；默认严格按固定版本）。

.PARAMETER Paths
    需要检查的目录，默认 core/include、core/src、test、demo/src、bench。

.EXAMPLE
    pip install clang-format==22.1.0
    pwsh -File scripts/format-check.ps1
    pwsh -File scripts/format-check.ps1 -Fix
#>
[CmdletBinding()]
param(
    [string]$ClangFormat = '',

    [switch]$Fix,

    [switch]$AllowAnyVersion,

    [string[]]$Paths = @('core/include', 'core/src', 'test', 'demo/src', 'bench')
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# 门禁基准版本：与 .github/workflows/ci.yml 的 format 作业保持一致。
$PinnedVersion = '22.1.0'
$PinnedMajor = '22.'

# 依次尝试：显式参数 → PATH → pip 安装位置（Windows 的 Store Python 与常规 Python 两种布局）。
function Resolve-ClangFormat
{
    if ($ClangFormat)
    {
        if (-not (Test-Path $ClangFormat))
        {
            throw "-ClangFormat 指向的文件不存在：$ClangFormat"
        }
        return $ClangFormat
    }

    $OnPath = Get-Command 'clang-format' -ErrorAction SilentlyContinue
    if ($OnPath)
    {
        return $OnPath.Source
    }

    $PipRoots = @(
        (Join-Path $env:LOCALAPPDATA 'Packages'),
        (Join-Path $env:APPDATA 'Python'),
        (Join-Path $env:LOCALAPPDATA 'Programs\Python')
    )
    foreach ($PipRoot in $PipRoots)
    {
        if (Test-Path $PipRoot)
        {
            $Found = Get-ChildItem -Path $PipRoot -Recurse -Filter 'clang-format.exe' -ErrorAction SilentlyContinue |
                Select-Object -First 1 -ExpandProperty FullName
            if ($Found)
            {
                return $Found
            }
        }
    }

    throw "未找到 clang-format。请先安装固定版本：pip install clang-format==$PinnedVersion"
}

$Tool = Resolve-ClangFormat
$VersionText = (& $Tool --version) -join ' '
Write-Host "clang-format: $Tool"
Write-Host "版本: $VersionText"

if ((-not $AllowAnyVersion) -and ($VersionText -notmatch [regex]::Escape($PinnedMajor)))
{
    throw "clang-format 版本不匹配：门禁基准是 $PinnedVersion，当前是 $VersionText。请 pip install clang-format==$PinnedVersion，或用 -AllowAnyVersion 临时绕过。"
}

$Files = @()
foreach ($Path in $Paths)
{
    if (Test-Path $Path)
    {
        $Files += Get-ChildItem -Path $Path -Recurse -File |
            Where-Object { $_.Extension -in '.h', '.hpp', '.cpp' } |
            Select-Object -ExpandProperty FullName
    }
}

if (-not $Files)
{
    throw '没有找到需要检查的源文件。'
}

Write-Host "检查 $($Files.Count) 个文件"

if ($Fix)
{
    & $Tool -i $Files
    if ($LASTEXITCODE -ne 0)
    {
        throw 'clang-format 就地格式化失败。'
    }
    Write-Host '已就地格式化。'
}

$Report = & $Tool --dry-run --Werror $Files 2>&1
$ExitCode = $LASTEXITCODE

$Violations = @($Report | Select-String -Pattern 'clang-format-violations' -SimpleMatch)
if ($Violations.Count -gt 0)
{
    Write-Host "发现 $($Violations.Count) 处格式违规（示例）："
    $Violations | Select-Object -First 20 | ForEach-Object { Write-Host "  $($_.Line)" }
}

if ($ExitCode -ne 0)
{
    throw "clang-format 门禁失败（exit=$ExitCode）。用 -Fix 就地格式化后再提交。"
}

Write-Host 'clang-format 门禁通过。'
