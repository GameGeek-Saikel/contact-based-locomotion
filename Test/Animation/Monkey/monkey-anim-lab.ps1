# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# Monkey test for the animation Lab: each seed drives synthetic WASD input and
# camera turns through the real movement + animation update path, then requires
# Idle, the four cardinal Walk clips, all four turn clips, and actual displacement.
#
# The binary is the single CBLDemo (--mode internal-reference-animation); the script passes --no-diagonal
# so the gate keeps meaning: with the native 8-way database a short 24-tick burst can
# stay on a diagonal clip, so cardinal coverage is not guaranteed. Native 8-way coverage
# is owned by CBLAnimationLabNative8Probe / CBLAnimationLabContinuousProbe.

[CmdletBinding()]
param(
    [int]$Seeds = 10,
    [int]$FirstSeed = 1
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$Exe = Join-Path $RepoRoot 'Build/out/dev/Demo/CBLDemo.exe'
if (-not (Test-Path -LiteralPath $Exe)) {
    throw "CBLDemo.exe not found: $Exe（先执行 Build\cbl.bat -Task all）"
}

$failures = 0
for ($index = 0; $index -lt $Seeds; ++$index) {
    $seed = $FirstSeed + $index
    $output = & $Exe --mode internal-reference-animation --monkey --seed $seed --no-diagonal 2>&1
    $exitCode = $LASTEXITCODE
    $ok = ($output | Select-String -Pattern 'MONKEY_OK' | Select-Object -Last 1)
    $stats = ($output | Select-String -Pattern 'MONKEY_STATS' | Select-Object -Last 1)
    if (-not $ok -or $exitCode -ne 0) {
        ++$failures
        Write-Host ("MONKEY_FAIL seed={0} exit={1}" -f $seed, $exitCode) -ForegroundColor Red
        $output | Select-Object -Last 20 | ForEach-Object { Write-Host "  $_" }
    }
    else {
        Write-Host ("MONKEY_PASS seed={0} {1}" -f $seed, $stats.Line)
    }
}

if ($failures -ne 0) {
    Write-Host ("MONKEY_BATCH_FAILED failures={0}" -f $failures) -ForegroundColor Red
    exit 1
}
Write-Host ("MONKEY_BATCH_OK seeds={0}" -f $Seeds) -ForegroundColor Green
exit 0
