# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    对仓库里的 C++ 源码执行 clang-format 门禁（手册 2.9）。

.DESCRIPTION
    格式化的权威配置是仓库根目录的 .clang-format；基准可执行文件固定为本机 LLVM 的
    clang-format 23.1.2——与 clang 编译门禁 Build/build-clang.ps1 用的是同一套 LLVM。

    为什么不用 IDE 内置副本：不同 clang-format 版本会给出不同排版结果，门禁的基准必须唯一。
    因此本脚本只从显式路径、$env:CBL_CLANG_ROOT、默认 LLVM 安装目录与 PATH 查找，
    找不到就报错并给出安装 LLVM 的指引。PyPI 的 clang-format wheel 已经弃用：23.1.2 没有
    对应的 PyPI 版本，CI 侧另行处理（见 .github/workflows/ci.yml 的 format 作业）。

    默认只检查不改动；加 -Fix 才就地格式化。

.PARAMETER ClangFormat
    clang-format 可执行文件路径；省略时依次找 $env:CBL_CLANG_ROOT\bin、D:\Program\LLVM\bin 与 PATH。

.PARAMETER Fix
    就地格式化，而不是只做检查。

.PARAMETER AllowAnyVersion
    允许非 23.1.2 的 clang-format（仅用于临时排查；默认严格按固定版本）。

.PARAMETER Paths
    需要检查的目录（相对仓库根解析），默认 Cbl、Animation、Bridge、Demo、Test、Benchmarks。
    这份目录清单与扩展名必须与 Build/lint-source-patterns.ps1 和 .github/workflows/ci.yml 的
    format 作业逐字一致，三处任一改动都要同步，否则会出现「本地过、CI 炸」的盲区。

.EXAMPLE
    pwsh -File Build/format-check.ps1
    pwsh -File Build/format-check.ps1 -Fix
#>
[CmdletBinding()]
param(
    [string]$ClangFormat = '',

    [switch]$Fix,

    [switch]$AllowAnyVersion,

    [string[]]$Paths = @('Cbl', 'Animation', 'Bridge', 'Demo', 'Test', 'Benchmarks')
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

# 门禁基准版本：与 .github/workflows/ci.yml 的 format 作业保持一致。
$PinnedVersion = '23.1.2'

# 本机专用的回退安装目录。它不是唯一入口：解析顺序为
# -ClangFormat 参数 → $env:CBL_CLANG_ROOT → 本常量 → PATH 上的 clang-format。
# 换机器时设 $env:CBL_CLANG_ROOT 即可，不需要改脚本。
$DefaultClangRoot = 'D:\Program\LLVM'

# 依次尝试：显式参数 → $env:CBL_CLANG_ROOT → 默认 LLVM 安装目录 → PATH。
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

    $Roots = @()
    if ($env:CBL_CLANG_ROOT)
    {
        $Roots += $env:CBL_CLANG_ROOT
    }
    $Roots += $DefaultClangRoot

    foreach ($Root in $Roots)
    {
        if (-not $Root)
        {
            continue
        }
        $Candidate = Join-Path $Root 'bin\clang-format.exe'
        if (Test-Path $Candidate)
        {
            return $Candidate
        }
    }

    $OnPath = Get-Command 'clang-format' -ErrorAction SilentlyContinue
    if ($OnPath)
    {
        return $OnPath.Source
    }

    throw ("未找到 clang-format {0}。请安装 LLVM {0}（其 bin\clang-format.exe 即门禁基准），" -f $PinnedVersion) +
        '把安装根目录设为 $env:CBL_CLANG_ROOT（默认回退 D:\Program\LLVM），或用 -ClangFormat 显式指定。'
}

$Tool = Resolve-ClangFormat
$VersionText = (& $Tool --version) -join ' '
Write-Host "clang-format: $Tool"
Write-Host "版本: $VersionText"

if ((-not $AllowAnyVersion) -and ($VersionText -notmatch [regex]::Escape($PinnedVersion)))
{
    throw "clang-format 版本不匹配：门禁基准是 LLVM $PinnedVersion，当前是 $VersionText。请改用 LLVM $PinnedVersion 自带的 clang-format（-ClangFormat 或 CBL_CLANG_ROOT），或用 -AllowAnyVersion 临时绕过。"
}

# 受检文件集：目录按仓库根解析，扩展名与另外两处保持同一份清单——
#   * Build/lint-source-patterns.ps1 的 $Paths 与 $Extensions；
#   * .github/workflows/ci.yml 的 format 作业（git ls-files 的 pathspec 与 grep 的扩展名）。
# 按仓库根解析而不是按当前目录，三处才会指向同一批文件。
$RepoRoot = Split-Path -Parent $PSScriptRoot

$Files = @()
foreach ($Path in $Paths)
{
    if ([System.IO.Path]::IsPathRooted($Path))
    {
        $Full = $Path
    }
    else
    {
        $Full = Join-Path $RepoRoot $Path
    }
    if (-not (Test-Path $Full))
    {
        continue
    }
    $Files += Get-ChildItem -Path $Full -Recurse -File |
        Where-Object { $_.Extension -in '.h', '.hpp', '.cpp', '.c' } |
        Select-Object -ExpandProperty FullName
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
