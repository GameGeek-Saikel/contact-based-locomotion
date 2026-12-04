# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    Build the Win64 demo and the Studio, then write the MegaGrants upload packages.
.DESCRIPTION
    Configures, builds and tests the release preset, verifies and packages the Studio,
    stages both packages, and writes deterministic zips plus a SHA-256 manifest under
    Build/out/megagrants. Upload the zips to the CBL Mega repository folder.
.PARAMETER SkipBuild
    Package the binaries already under Build/out/release and Tools/release.
.EXAMPLE
    Build\package-megagrants.ps1
.EXAMPLE
    Build\package-megagrants.ps1 -SkipBuild
#>

[CmdletBinding()]
param(
    [switch]$SkipBuild
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$root = Split-Path -Parent $PSScriptRoot
$stageRoot = Join-Path $root 'Build\out\megagrants'
$demoExe = Join-Path $root 'Build\out\release\Demo\CBLDemo.exe'
$packaging = Join-Path $PSScriptRoot 'packaging'

$versionLine = Select-String -Path (Join-Path $root 'CMakeLists.txt') -Pattern '^\s*VERSION\s+([0-9]+\.[0-9]+\.[0-9]+)' | Select-Object -First 1
if ($null -eq $versionLine) { throw 'Cannot read the project version from CMakeLists.txt.' }
$version = $versionLine.Matches[0].Groups[1].Value

$studioPackage = Get-Content (Join-Path $root 'Tools\package.json') -Raw | ConvertFrom-Json
$studioZip = Join-Path $root ('Tools\release\locomotion-parameter-studio-' + $studioPackage.version + '.zip')

if (-not $SkipBuild) {
    Push-Location $root
    try {
        & (Join-Path $PSScriptRoot 'cbl.bat') -Task all -Preset release -NoPause
        if ($LASTEXITCODE -ne 0) { throw 'The release build or its tests failed.' }
    } finally {
        Pop-Location
    }
    Push-Location (Join-Path $root 'Tools')
    try {
        npm run verify
        if ($LASTEXITCODE -ne 0) { throw 'The Studio verify step failed.' }
        npm run build:standalone
        if ($LASTEXITCODE -ne 0) { throw 'The Studio standalone build failed.' }
        npm run release
        if ($LASTEXITCODE -ne 0) { throw 'The Studio release archive failed.' }
    } finally {
        Pop-Location
    }
}

if (-not (Test-Path $demoExe)) { throw "Missing $demoExe. Build the release preset first." }
if (-not (Test-Path $studioZip)) { throw "Missing $studioZip. Build the Studio release first." }

if (Test-Path $stageRoot) { Remove-Item $stageRoot -Recurse -Force }
New-Item -ItemType Directory -Path $stageRoot | Out-Null

# Demo package: the executable, the assets it resolves next to itself, and the launcher.
$demoName = "CBL-Demo-$version-win64"
$demoStage = Join-Path $stageRoot $demoName
New-Item -ItemType Directory -Path $demoStage | Out-Null
Copy-Item -Path $demoExe -Destination $demoStage
Copy-Item -Path (Join-Path $root 'Demo\Assets') -Destination (Join-Path $demoStage 'Demo\Assets') -Recurse
Copy-Item -Path (Join-Path $root 'LICENSE') -Destination $demoStage
Copy-Item -Path (Join-Path $packaging 'README-demo.txt') -Destination (Join-Path $demoStage 'README.txt')
Copy-Item -Path (Join-Path $packaging 'Run-CBLDemo.bat') -Destination $demoStage

Add-Type -AssemblyName System.IO.Compression.FileSystem
$demoZip = Join-Path $stageRoot ($demoName + '.zip')
[System.IO.Compression.ZipFile]::CreateFromDirectory($demoStage, $demoZip, [System.IO.Compression.CompressionLevel]::Optimal, $true)
Copy-Item -Path $studioZip -Destination $stageRoot

# Manifest: the uploader needs the exact names, sizes and hashes.
$rows = Get-ChildItem -Path $stageRoot -Filter '*.zip' | Sort-Object Name | ForEach-Object {
    $hash = (Get-FileHash -Path $_.FullName -Algorithm SHA256).Hash
    $size = [math]::Round($_.Length / 1MB, 1)
    $contents = if ($_.Name -like 'CBL-Demo*') { 'CBLDemo.exe, Demo/Assets, Run-CBLDemo.bat, README.txt, LICENSE' } else { 'single-file HTML Studio, Demo/Assets CC0 packs, Run-Studio.bat, Serve-Studio.ps1, README, LICENSE, notices' }
    "| $($_.Name) | $size | ``$hash`` | $contents |"
}
$manifest = @(
    '# CBL - Mega upload manifest',
    '',
    'Target folder: https://mega.nz/folder/ENgF0LDQ#vu1__b2pwN5ESFu_hSMGGw',
    '',
    '| File | Size (MB) | SHA-256 | Contents |',
    '|---|---|---|---|',
    $rows
    '',
    'The demo archive is Win64; the Studio archive runs in any current browser on Windows.',
    'Neither archive needs an installer, an engine, or network access.',
    'Upload them to the repository root; keep the file names unchanged so the application',
    'documents keep matching.',
    ''
)
Set-Content -Path (Join-Path $stageRoot 'UPLOAD-MANIFEST.md') -Value $manifest -Encoding utf8

Write-Host 'Package directory:' (Resolve-Path $stageRoot)
Get-ChildItem -Path $stageRoot | Select-Object Name, Length | Format-Table -AutoSize
