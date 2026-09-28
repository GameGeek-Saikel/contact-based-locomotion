# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    死常量扫描：找出定义了但从未被使用的 constexpr 常量。

.DESCRIPTION
    对 core/、test/、bench/、demo/src/ 下所有 .h/.hpp/.cpp，匹配

        [inline|static] constexpr <类型> <名字> { ... }   或   = ...

    形式的定义，统计该名字在扫描集内的出现次数。默认判据是**全树未被使用**（出现次数 ≤ 1，只有
    定义本身）——那才是真正的死常量；"只在别的文件里被使用"的公共契约常量只作为信息列出，
    除非加 -IncludeSameFileOnly 把它也判为失败。

    这是对"MSVC 过、GCC/clang 才报"这一盲区的补充守卫（本地编译侧还有 scripts/build-clang.ps1）：CI 红之前先在本地跑它。
    只报可疑项，不自动删除。

.PARAMETER Root
    仓库根目录；默认取脚本所在目录的上一级。

.PARAMETER Paths
    相对根目录的扫描目录，默认 core、test、bench、demo/src。

.PARAMETER Allow
    名字正则白名单，命中即跳过（可多次传入）。

.PARAMETER IncludeSameFileOnly
    严格模式：把"只在本文件之外使用"的常量也判为可疑。

.EXAMPLE
    pwsh -File scripts/lint-dead-constants.ps1
    pwsh -File scripts/lint-dead-constants.ps1 -IncludeSameFileOnly
#>
[CmdletBinding()]
param(
    [string]$Root = (Split-Path -Parent $PSScriptRoot),
    [string[]]$Paths = @('core', 'test', 'bench', 'demo/src'),
    [string[]]$Allow = @(),
    [switch]$IncludeSameFileOnly
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$Extensions = @('.h', '.hpp', '.cpp')
$Files = New-Object System.Collections.Generic.List[string]
foreach ($Path in $Paths)
{
    $Full = Join-Path $Root $Path
    if (-not (Test-Path $Full))
    {
        continue
    }
    Get-ChildItem -Path $Full -Recurse -File |
        Where-Object { $Extensions -contains $_.Extension } |
        ForEach-Object { $Files.Add($_.FullName) }
}

if ($Files.Count -eq 0)
{
    throw "没有找到需要扫描的源文件：$Root"
}

$Contents = @{}
foreach ($File in $Files)
{
    $Contents[$File] = [System.IO.File]::ReadAllText($File)
}

# constexpr <类型> <名字> { ... } 或 = ...；类型里允许 ::、模板尖括号、空格、指针/引用与逗号。
$DefinitionRegex = [regex]'^\s*(?:(?:inline|static)\s+)*constexpr\s+[A-Za-z_][\w:<>,\s\*&]*?\s+([A-Za-z_]\w*)\s*[\{=]'

$Definitions = New-Object System.Collections.Generic.List[object]
foreach ($File in $Files)
{
    $Lines = $Contents[$File] -split "`r?`n"
    for ($Index = 0; $Index -lt $Lines.Count; $Index++)
    {
        $Line = $Lines[$Index]
        if ($Line -notmatch 'constexpr') { continue }
        if ($Line -match 'CBL-ALLOW:') { continue }
        if ($Line -match '^\s*(//|\*|/\*)') { continue }
        $Match = $DefinitionRegex.Match($Line)
        if (-not $Match.Success) { continue }
        $Definitions.Add([pscustomobject]@{
            File = $File
            Line = $Index + 1
            Name = $Match.Groups[1].Value
        })
    }
}

$Violations = New-Object System.Collections.Generic.List[string]
$PublicOnly = New-Object System.Collections.Generic.List[string]

foreach ($Definition in $Definitions)
{
    $Skipped = $false
    foreach ($Pattern in $Allow)
    {
        if ($Definition.Name -match $Pattern)
        {
            $Skipped = $true
            break
        }
    }
    if ($Skipped)
    {
        continue
    }

    $NamePattern = "\b$([regex]::Escape($Definition.Name))\b"
    $TreeCount = 0
    foreach ($File in $Files)
    {
        $TreeCount += [regex]::Matches($Contents[$File], $NamePattern).Count
    }

    $Relative = $Definition.File.Substring($Root.Length).TrimStart([char[]]@('\', '/'))

    if ($TreeCount -le 1)
    {
        $Violations.Add("${Relative}:$($Definition.Line): 未使用常量 '$($Definition.Name)'")
        continue
    }

    $SameCount = [regex]::Matches($Contents[$Definition.File], $NamePattern).Count
    if ($SameCount -le 1)
    {
        $Message = "${Relative}:$($Definition.Line): 同文件未使用（全树 $TreeCount 次）'$($Definition.Name)'"
        if ($IncludeSameFileOnly)
        {
            $Violations.Add($Message)
        }
        else
        {
            $PublicOnly.Add($Message)
        }
    }
}

Write-Host "死常量扫描：$($Files.Count) 个文件、$($Definitions.Count) 个 constexpr 定义。"

if ($PublicOnly.Count -gt 0)
{
    Write-Host "同文件未使用但被其它文件引用的公共契约常量（默认不判失败；-IncludeSameFileOnly 可改为失败）："
    $PublicOnly | ForEach-Object { Write-Host "  $_" }
}

if ($Violations.Count -gt 0)
{
    Write-Host "发现 $($Violations.Count) 条疑似死常量："
    $Violations | ForEach-Object { Write-Host "  $_" }
    exit 1
}

Write-Host '死常量扫描通过。'
