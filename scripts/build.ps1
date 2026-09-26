# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    注入 Visual Studio 工具链环境并驱动 CMake 配置、构建与测试。

.DESCRIPTION
    本机 C++ 工具链安装在 Visual Studio BuildTools 内、不在 PATH 上，
    因此先由 vcvars64.bat 导入环境，再调用 CMake。

.PARAMETER Action
    Configure / Build / Test / All / Clean。

.PARAMETER Preset
    CMake 配置预设名。

.PARAMETER SshGit
    受限网络下把第三方依赖地址切到 SSH（本机 HTTPS 到 GitHub 被重置）。

.EXAMPLE
    pwsh -File scripts/build.ps1 -Action All -SshGit
#>
[CmdletBinding()]
param(
    [ValidateSet('Configure', 'Build', 'Test', 'All', 'Clean')]
    [string]$Action = 'All',

    [ValidateSet('debug', 'release', 'relwithdebinfo')]
    [string]$Preset = 'relwithdebinfo',

    [switch]$SshGit
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

function Find-VcVars64
{
    $Vswhere = Join-Path (@($env:ProgramFiles, [Environment]::GetFolderPath('ProgramFilesX86')) | Where-Object { $_ } | Select-Object -First 1) 'Microsoft Visual Studio\Installer\vswhere.exe'

    $Candidates = @()
    if (Test-Path $Vswhere)
    {
        $InstallPaths = & $Vswhere -all -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
        foreach ($InstallPath in $InstallPaths)
        {
            $Candidates += (Join-Path $InstallPath 'VC\Auxiliary\Build\vcvars64.bat')
        }
    }

    foreach ($Root in @('D:\Program\Microsoft Visual Studio', (Join-Path $env:ProgramFiles 'Microsoft Visual Studio')))
    {
        if (Test-Path $Root)
        {
            $Candidates += (Get-ChildItem -Path $Root -Filter 'vcvars64.bat' -Recurse -ErrorAction SilentlyContinue |
                Select-Object -ExpandProperty FullName)
        }
    }

    foreach ($Candidate in $Candidates)
    {
        if ($Candidate -and (Test-Path $Candidate))
        {
            return $Candidate
        }
    }
    return $null
}

function Import-VcVarsEnvironment([string]$InVcVars)
{
    $Lines = & cmd.exe /c "`"$InVcVars`" >nul 2>&1 && set"
    foreach ($Line in $Lines)
    {
        if ($Line -match '^(?<Name>[^=]+)=(?<Value>.*)$')
        {
            Set-Item -Path ('env:' + $Matches['Name']) -Value $Matches['Value']
        }
    }
}

$RepoRoot = Split-Path -Parent $PSScriptRoot
$BuildRoot = Join-Path $RepoRoot 'build/out'

if ($Action -eq 'Clean')
{
    if (Test-Path $BuildRoot)
    {
        Remove-Item -Recurse -Force $BuildRoot
        Write-Host "已清除 $BuildRoot"
    }
    return
}

$VcVars = Find-VcVars64
if (-not $VcVars)
{
    throw '未找到 vcvars64.bat，请安装 Visual Studio BuildTools（含 C++ 生成工具）。'
}
Write-Host "工具链: $VcVars"
Import-VcVarsEnvironment $VcVars

$ExtraArgs = @()
if ($SshGit)
{
    $ExtraArgs += '-DCBL_GOOGLETEST_REPOSITORY=git@github.com:google/googletest.git'
    $ExtraArgs += '-DCBL_SDL3_REPOSITORY=git@github.com:libsdl-org/SDL.git'
    $ExtraArgs += '-DCBL_CGLTF_REPOSITORY=git@github.com:jkuhlmann/cgltf.git'
    $ExtraArgs += '-DCBL_GLM_REPOSITORY=git@github.com:g-truc/glm.git'
    $ExtraArgs += '-DCBL_STB_REPOSITORY=git@github.com:nothings/stb.git'
    $ExtraArgs += '-DCBL_IMGUI_REPOSITORY=git@github.com:ocornut/imgui.git'
}

Push-Location $RepoRoot
try
{
    if ($Action -in @('Configure', 'All'))
    {
        Write-Host '===== CONFIGURE ====='
        & cmake --preset $Preset @ExtraArgs
        if ($LASTEXITCODE -ne 0) { throw 'CMake 配置失败。' }
    }

    if ($Action -in @('Build', 'All'))
    {
        Write-Host '===== BUILD ====='
        & cmake --build --preset $Preset
        if ($LASTEXITCODE -ne 0) { throw 'CMake 构建失败。' }
    }

    if ($Action -in @('Test', 'All'))
    {
        Write-Host '===== TEST ====='
        & ctest --preset $Preset
        if ($LASTEXITCODE -ne 0) { throw '测试失败。' }
    }
}
finally
{
    Pop-Location
}
