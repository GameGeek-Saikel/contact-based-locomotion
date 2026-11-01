# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# Monkey test for CBLAnimationLab: each seed drives synthetic WASD input and
# camera turns through the real movement + animation update path, then requires
# Idle, all eight Walk clips, all four turn clips, and actual displacement.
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
$Exe = Join-Path $RepoRoot 'Build/out/dev/Demo/CBLAnimationLab.exe'
if (-not (Test-Path -LiteralPath $Exe)) {
    throw "CBLAnimationLab.exe not found: $Exe"
}

$Modes = if ($Mode -eq 'both') { @('mm', 'sm') } else { @($Mode) }
$failures = 0
foreach ($currentMode in $Modes) {
    $modeFlag = if ($currentMode -eq 'mm') { '--mm' } else { '--no-mm' }
    for ($index = 0; $index -lt $Seeds; ++$index) {
        $seed = $FirstSeed + $index
        $output = & $Exe --monkey --seed $seed $modeFlag 2>&1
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
