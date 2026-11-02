# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# Monkey test for the animation Lab: each seed drives synthetic WASD input and
# camera turns through the real movement + animation update path, then requires
# Idle, the four cardinal Walk clips, all four turn clips, and actual displacement.
#
# The binary is the single CBLDemo (--mode animation); mode=mm passes --no-diagonal so
# the gate keeps meaning: with the native 8-way database a short 24-tick burst can stay
# on a diagonal clip, so cardinal coverage is not guaranteed. Native 8-way coverage is
# owned by CBLAnimationLabNative8Probe / CBLAnimationLabContinuousProbe.
# Mode=mm exercises Motion Matching; Mode=sm exercises the hard-switch fallback.

[CmdletBinding()]
param(
    [int]$Seeds = 10,
    [int]$FirstSeed = 1,
    [ValidateSet('mm', 'sm', 'both')]
    [string]$Mode = 'both'
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$Exe = Join-Path $RepoRoot 'Build/out/dev/Demo/CBLDemo.exe'
if (-not (Test-Path -LiteralPath $Exe)) {
    throw "CBLDemo.exe not found: $Exe（先执行 pwsh -File Build/cbl.ps1 -Task all）"
}

$Modes = if ($Mode -eq 'both') { @('mm', 'sm') } else { @($Mode) }
$failures = 0
foreach ($currentMode in $Modes) {
    # 与 ctest 注册的 CBLAnimationLabMonkey / ...StateMachine 保持同一组开关。
    # 外层 @(...) 不能省：单元素分支会让 if 表达式退化成 String，@ 展开就不是「一个参数」了。
    $modeFlags = @(if ($currentMode -eq 'mm') { '--mm', '--no-diagonal' } else { '--no-mm' })
    for ($index = 0; $index -lt $Seeds; ++$index) {
        $seed = $FirstSeed + $index
        $output = & $Exe --mode animation --monkey --seed $seed @modeFlags 2>&1
        $exitCode = $LASTEXITCODE
        $ok = ($output | Select-String -Pattern 'MONKEY_OK' | Select-Object -Last 1)
        $stats = ($output | Select-String -Pattern 'MONKEY_STATS' | Select-Object -Last 1)
        if (-not $ok -or $exitCode -ne 0) {
            ++$failures
            Write-Host ("MONKEY_FAIL mode={0} seed={1} exit={2}" -f $currentMode, $seed, $exitCode) -ForegroundColor Red
            $output | Select-Object -Last 20 | ForEach-Object { Write-Host "  $_" }
        }
        else {
            Write-Host ("MONKEY_PASS mode={0} seed={1} {2}" -f $currentMode, $seed, $stats.Line)
        }
    }
}

if ($failures -ne 0) {
    Write-Host ("MONKEY_BATCH_FAILED failures={0}" -f $failures) -ForegroundColor Red
    exit 1
}
Write-Host ("MONKEY_BATCH_OK seeds={0} modes={1}" -f $Seeds, ($Modes -join ',')) -ForegroundColor Green
exit 0
