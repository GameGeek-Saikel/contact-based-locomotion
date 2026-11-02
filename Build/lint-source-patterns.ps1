# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    源码模式扫描：把「MSVC 过、GCC/clang 才报」的静态盲区前移成一份可扩展的规则清单。

.DESCRIPTION
    本地已有 clang 编译门禁（Build/build-clang.ps1），CI 还会在三个系统上跑 GCC/clang，但仍有一类
    问题只在源码形态上可判，且反复出现「本地全绿、CI 红」。本脚本把
    这些编译器特定但可静态判定的模式集中成规则清单，本地与 CI 用同一份判据。

    规则清单（每条规则都支持行内豁免注释与 -Allow 正则白名单）：

    1. NoDiscardVoid  [[nodiscard]] 应用于 void 返回类型。
       依据：GCC 的 -Werror=attributes 与 clang 的 -Werror,-Wignored-attributes 都直接报错，
       而 MSVC 只给一条可能被忽略的提示。判定会跳过 [[...]] 之后的 inline/static/constexpr 等
       说明符，并区分 void、void* 与 void (*)()。
    2. DeadConstants  定义了但全树从未使用的 constexpr 常量。
       依据：GCC/clang 的 -Wunused-const-variable（本脚本已取代并删除了早期的独立死常量扫描脚本），
       本脚本接管该规则并保留其 -IncludeSameFileOnly 严格模式。

    只报不删；命中任何违规以退出码 1 结束。新增规则只需在规则注册表与主循环里各加一项。

.PARAMETER Root
    仓库根目录；默认取脚本所在目录的上一级。

.PARAMETER Paths
    相对根目录的扫描目录，默认 Cbl、Animation、Bridge、Demo、Test、Benchmarks。
    这份目录清单与扩展名必须与 Build/format-check.ps1 和 .github/workflows/ci.yml 的
    format 作业逐字一致，三处任一改动都要同步，否则会出现「本地过、CI 炸」的盲区。

.PARAMETER Allow
    正则白名单，按「相对路径:行号:消息」匹配，命中即跳过（可多次传入）。

.PARAMETER Rule
    只跑指定规则名（可多次传入）；默认跑全部。

.PARAMETER IncludeSameFileOnly
    DeadConstants 严格模式：把「只在本文件之外使用」的常量也判为违规。

.PARAMETER ListRules
    列出规则清单后退出。

.EXAMPLE
    pwsh -File Build/lint-source-patterns.ps1
    pwsh -File Build/lint-source-patterns.ps1 -Rule NoDiscardVoid
    pwsh -File Build/lint-source-patterns.ps1 -Allow 'DemoRunner'
#>
[CmdletBinding()]
param(
    [string]$Root = (Split-Path -Parent $PSScriptRoot),
    [string[]]$Paths = @('Cbl', 'Animation', 'Bridge', 'Demo', 'Test', 'Benchmarks'),
    [string[]]$Allow = @(),
    [string[]]$Rule = @(),
    [switch]$IncludeSameFileOnly,
    [switch]$ListRules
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

# 统一成绝对路径：相对路径下 Substring(Root.Length) 会算错相对文件名。
$Root = (Resolve-Path -LiteralPath $Root).Path

# 规则注册表：Name 是稳定标识，Description 会出现在 -ListRules 与汇总里。
$Script:Rules = @(
    [pscustomobject]@{
        Name        = 'NoDiscardVoid'
        Description = '[[nodiscard]] 应用于 void 返回类型（GCC -Werror=attributes / clang -Wignored-attributes）'
    },
    [pscustomobject]@{
        Name        = 'DeadConstants'
        Description = '定义了但全树从未使用的 constexpr 常量（GCC/clang -Wunused-const-variable）'
    }
)

if ($ListRules)
{
    foreach ($RegisteredRule in $Script:Rules)
    {
        Write-Host (('{0}: {1}' -f $RegisteredRule.Name, $RegisteredRule.Description))
    }
    exit 0
}

$SelectedRules = @()
foreach ($RegisteredRule in $Script:Rules)
{
    if (($Rule.Count -eq 0) -or ($Rule -contains $RegisteredRule.Name))
    {
        $SelectedRules += $RegisteredRule
    }
}
if ($SelectedRules.Count -eq 0)
{
    throw ('没有匹配的规则：{0}。用 -ListRules 查看可用规则。' -f ($Rule -join ', '))
}

# 收集扫描文件。扩展名与目录清单与另外两处逐字一致：
#   * Build/format-check.ps1 的 $Paths 与扩展名过滤；
#   * .github/workflows/ci.yml 的 format 作业（git ls-files 的 pathspec 与 grep 的扩展名）。
$Extensions = @('.h', '.hpp', '.cpp', '.c')
$Files = New-Object System.Collections.Generic.List[string]
foreach ($ScanPath in $Paths)
{
    $Full = Join-Path $Root $ScanPath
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
    throw ('没有找到需要扫描的源文件：{0}' -f $Root)
}

# 把注释替换成空格、保留换行与字符串字面量，长度与行结构不变，便于按偏移定位行号。
function ConvertTo-CommentFree([string]$Text)
{
    $Chars = $Text.ToCharArray()
    $State = 'Normal'
    $Index = 0
    while ($Index -lt $Chars.Length)
    {
        $Char = $Chars[$Index]
        if ($State -eq 'Normal')
        {
            if (($Char -eq '/') -and (($Index + 1) -lt $Chars.Length))
            {
                $Next = $Chars[$Index + 1]
                if ($Next -eq '/')
                {
                    $Chars[$Index] = ' '
                    $Chars[$Index + 1] = ' '
                    $Index += 2
                    $State = 'LineComment'
                    continue
                }
                if ($Next -eq '*')
                {
                    $Chars[$Index] = ' '
                    $Chars[$Index + 1] = ' '
                    $Index += 2
                    $State = 'BlockComment'
                    continue
                }
            }
            if ($Char -eq '"')
            {
                $State = 'DoubleString'
                $Index++
                continue
            }
            if ($Char -eq [char]39)
            {
                $State = 'SingleString'
                $Index++
                continue
            }
            $Index++
            continue
        }
        if ($State -eq 'LineComment')
        {
            if ($Char -eq [char]10)
            {
                $State = 'Normal'
                $Index++
                continue
            }
            $Chars[$Index] = ' '
            $Index++
            continue
        }
        if ($State -eq 'BlockComment')
        {
            if (($Char -eq '*') -and (($Index + 1) -lt $Chars.Length) -and ($Chars[$Index + 1] -eq '/'))
            {
                $Chars[$Index] = ' '
                $Chars[$Index + 1] = ' '
                $Index += 2
                $State = 'Normal'
                continue
            }
            if ($Char -ne [char]10)
            {
                $Chars[$Index] = ' '
            }
            $Index++
            continue
        }
        if ($State -eq 'DoubleString')
        {
            if (($Char -eq [char]92) -and (($Index + 1) -lt $Chars.Length))
            {
                $Index += 2
                continue
            }
            if ($Char -eq '"')
            {
                $State = 'Normal'
            }
            $Index++
            continue
        }
        if ($State -eq 'SingleString')
        {
            if (($Char -eq [char]92) -and (($Index + 1) -lt $Chars.Length))
            {
                $Index += 2
                continue
            }
            if ($Char -eq [char]39)
            {
                $State = 'Normal'
            }
            $Index++
            continue
        }
    }
    return -join $Chars
}

# 行首偏移表 + 二分查找：把字符偏移换成 1 基行号。
function Get-LineStarts([string]$Text)
{
    $Starts = New-Object System.Collections.Generic.List[int]
    $Starts.Add(0)
    for ($Index = 0; $Index -lt $Text.Length; $Index++)
    {
        if ($Text[$Index] -eq [char]10)
        {
            $Starts.Add($Index + 1)
        }
    }
    return $Starts
}

function Get-LineOfIndex($Starts, [int]$Index)
{
    $Low = 0
    $High = $Starts.Count - 1
    while ($Low -lt $High)
    {
        $Mid = [int](($Low + $High + 1) / 2)
        if ($Starts[$Mid] -le $Index)
        {
            $Low = $Mid
        }
        else
        {
            $High = $Mid - 1
        }
    }
    return $Low + 1
}

# 规则 1：[[nodiscard]] 后的第一个返回类型是 void。
$Script:DeclarationSpecifiers = @(
    'inline', 'static', 'constexpr', 'consteval', 'constinit', 'extern', 'virtual', 'friend', 'explicit'
)

function Find-NoDiscardVoid([string]$Code)
{
    $Results = New-Object System.Collections.Generic.List[object]
    $Pattern = [regex]'\[\[\s*nodiscard\s*\]\]'
    foreach ($Match in $Pattern.Matches($Code))
    {
        $Index = $Match.Index + $Match.Length
        $Guard = 0
        while (($Index -lt $Code.Length) -and ($Guard -lt 64))
        {
            $Guard++
            while (($Index -lt $Code.Length) -and [char]::IsWhiteSpace($Code[$Index]))
            {
                $Index++
            }
            if ($Index -ge $Code.Length)
            {
                break
            }
            if (($Code[$Index] -eq '[') -and (($Index + 1) -lt $Code.Length) -and ($Code[$Index + 1] -eq '['))
            {
                $Close = $Code.IndexOf(']]', $Index)
                if ($Close -lt 0)
                {
                    break
                }
                $Index = $Close + 2
                continue
            }
            $SkippedSpecifier = $false
            foreach ($Specifier in $Script:DeclarationSpecifiers)
            {
                if (($Index + $Specifier.Length) -le $Code.Length)
                {
                    if ($Code.Substring($Index, $Specifier.Length) -ceq $Specifier)
                    {
                        $After = $Index + $Specifier.Length
                        if (($After -ge $Code.Length) -or
                            (-not ([char]::IsLetterOrDigit($Code[$After]) -or ($Code[$After] -eq '_'))))
                        {
                            $Index = $After
                            $SkippedSpecifier = $true
                            break
                        }
                    }
                }
            }
            if ($SkippedSpecifier)
            {
                continue
            }

            if ((($Index + 4) -le $Code.Length) -and ($Code.Substring($Index, 4) -ceq 'void'))
            {
                $After = $Index + 4
                if (($After -ge $Code.Length) -or
                    (-not ([char]::IsLetterOrDigit($Code[$After]) -or ($Code[$After] -eq '_'))))
                {
                    $Name = $After
                    while (($Name -lt $Code.Length) -and [char]::IsWhiteSpace($Code[$Name]))
                    {
                        $Name++
                    }
                    if ($Name -lt $Code.Length)
                    {
                        $First = $Code[$Name]
                        if ([char]::IsLetter($First) -or ($First -eq '_') -or ($First -eq '~'))
                        {
                            $NameEnd = $Name
                            while (($NameEnd -lt $Code.Length) -and
                                   ([char]::IsLetterOrDigit($Code[$NameEnd]) -or ($Code[$NameEnd] -eq '_') -or
                                    ($Code[$NameEnd] -eq '~')))
                            {
                                $NameEnd++
                            }
                            $FoundName = $Code.Substring($Name, $NameEnd - $Name)
                            $Results.Add([pscustomobject]@{
                                Index    = $Match.Index
                                EndIndex = $NameEnd
                                Message  = ("[[nodiscard]] 应用于 void 返回类型 '{0}'" -f $FoundName)
                            })
                        }
                    }
                }
            }
            break
        }
    }
    return $Results
}

# 规则 2：constexpr 定义在全树只出现一次（即只有定义本身）。
$Script:DefinitionRegex = [regex]'^\s*(?:(?:inline|static)\s+)*constexpr\s+[A-Za-z_][\w:<>,\s\*&]*?\s+([A-Za-z_]\w*)\s*[\{=]'

# 读取内容并预处理。
$RawContents = @{}
$CodeContents = @{}
$LineStarts = @{}
foreach ($File in $Files)
{
    $Text = [System.IO.File]::ReadAllText($File)
    $RawContents[$File] = $Text
    $CodeContents[$File] = ConvertTo-CommentFree $Text
    $LineStarts[$File] = Get-LineStarts $Text
}

$RuleHits = @{}
$RuleExempt = @{}
foreach ($SelectedRule in $SelectedRules)
{
    $RuleHits[$SelectedRule.Name] = New-Object System.Collections.Generic.List[string]
    $RuleExempt[$SelectedRule.Name] = 0
}
$Informational = New-Object System.Collections.Generic.List[string]

function Test-Allowed([string]$Relative, [int]$Line, [string]$Message)
{
    $Subject = ('{0}:{1}: {2}' -f $Relative, $Line, $Message)
    foreach ($Pattern in $Allow)
    {
        if ($Subject -match $Pattern)
        {
            return $true
        }
    }
    return $false
}

function Test-InlineExempt([string]$File, [int]$StartIndex, [int]$EndIndex)
{
    $Text = $RawContents[$File]
    $FirstLine = Get-LineOfIndex $LineStarts[$File] $StartIndex
    $LastLine = Get-LineOfIndex $LineStarts[$File] $EndIndex
    $Lines = [regex]::Split($Text, "\r?\n")
    for ($Line = $FirstLine; ($Line -le $LastLine) -and ($Line -le $Lines.Count); $Line++)
    {
        if ($Lines[$Line - 1] -match 'CBL-ALLOW:')
        {
            return $true
        }
    }
    return $false
}

if ($SelectedRules.Name -contains 'NoDiscardVoid')
{
    $RuleName = 'NoDiscardVoid'
    foreach ($File in $Files)
    {
        $Relative = $File.Substring($Root.Length).TrimStart([char[]]@('\', '/'))
        foreach ($Found in (Find-NoDiscardVoid $CodeContents[$File]))
        {
            $Line = Get-LineOfIndex $LineStarts[$File] $Found.Index
            if ((Test-InlineExempt $File $Found.Index $Found.EndIndex) -or
                (Test-Allowed $Relative $Line $Found.Message))
            {
                $RuleExempt[$RuleName]++
                continue
            }
            $RuleHits[$RuleName].Add(('{0}:{1}: {2}' -f $Relative, $Line, $Found.Message))
        }
    }
}

if ($SelectedRules.Name -contains 'DeadConstants')
{
    $RuleName = 'DeadConstants'
    $Definitions = New-Object System.Collections.Generic.List[object]
    foreach ($File in $Files)
    {
        $Lines = [regex]::Split($RawContents[$File], "\r?\n")
        for ($Index = 0; $Index -lt $Lines.Count; $Index++)
        {
            $Line = $Lines[$Index]
            if ($Line -notmatch 'constexpr')
            {
                continue
            }
            if ($Line -match 'CBL-ALLOW:')
            {
                continue
            }
            if ($Line -match '^\s*(//|\*|/\*)')
            {
                continue
            }
            $Match = $Script:DefinitionRegex.Match($Line)
            if (-not $Match.Success)
            {
                continue
            }
            $Definitions.Add([pscustomobject]@{
                File = $File
                Line = $Index + 1
                Name = $Match.Groups[1].Value
            })
        }
    }

    foreach ($Definition in $Definitions)
    {
        $NamePattern = ('\b{0}\b' -f [regex]::Escape($Definition.Name))
        $TreeCount = 0
        foreach ($File in $Files)
        {
            $TreeCount += [regex]::Matches($RawContents[$File], $NamePattern).Count
        }
        $Relative = $Definition.File.Substring($Root.Length).TrimStart([char[]]@('\', '/'))
        if ($TreeCount -le 1)
        {
            $Message = ("未使用常量 '{0}'" -f $Definition.Name)
            if (Test-Allowed $Relative $Definition.Line $Message)
            {
                $RuleExempt[$RuleName]++
                continue
            }
            $RuleHits[$RuleName].Add(('{0}:{1}: {2}' -f $Relative, $Definition.Line, $Message))
            continue
        }

        $SameCount = [regex]::Matches($RawContents[$Definition.File], $NamePattern).Count
        if ($SameCount -le 1)
        {
            $Message = ("同文件未使用（全树 {0} 次）'{1}'" -f $TreeCount, $Definition.Name)
            if (Test-Allowed $Relative $Definition.Line $Message)
            {
                $RuleExempt[$RuleName]++
                continue
            }
            if ($IncludeSameFileOnly)
            {
                $RuleHits[$RuleName].Add(('{0}:{1}: {2}' -f $Relative, $Definition.Line, $Message))
            }
            else
            {
                $Informational.Add(('{0}:{1}: {2}' -f $Relative, $Definition.Line, $Message))
            }
        }
    }
}

$TotalHits = 0
Write-Host ('源码模式扫描：{0} 个文件、{1} 条规则。' -f $Files.Count, $SelectedRules.Count)
foreach ($SelectedRule in $SelectedRules)
{
    $Hits = $RuleHits[$SelectedRule.Name].Count
    $TotalHits += $Hits
    Write-Host ('  [{0}] 命中 {1}、豁免 {2}' -f $SelectedRule.Name, $Hits, $RuleExempt[$SelectedRule.Name])
}

if ($Informational.Count -gt 0)
{
    Write-Host '同文件未使用但被其它文件引用的公共契约常量（默认不判失败；-IncludeSameFileOnly 可改为失败）：'
    $Informational | ForEach-Object { Write-Host ('  {0}' -f $_) }
}

if ($TotalHits -gt 0)
{
    Write-Host ('发现 {0} 条源码模式违规：' -f $TotalHits)
    foreach ($SelectedRule in $SelectedRules)
    {
        foreach ($Hit in $RuleHits[$SelectedRule.Name])
        {
            Write-Host ('  [{0}] {1}' -f $SelectedRule.Name, $Hit)
        }
    }
    exit 1
}

Write-Host '源码模式扫描通过。'
