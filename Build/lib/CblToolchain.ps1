# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file CblToolchain.ps1
# @brief 脚本层共享：git 非交互、Visual Studio 环境、网络预检与仓库路径。
#
# 这些函数原本在 Build/build.ps1 与 Build/build-clang.ps1 里各存一份。两道门禁
# 的差别应当只有"用哪个编译器、开哪组告警"，其余步骤复制两份就会在换机器/升级
# 工具链时一半生效一半不生效——例如 vcvars 搜索只改一处，另一处仍指向旧路径。

Set-StrictMode -Version Latest

<#
.SYNOPSIS
    让 git 与 ssh 永不进入交互。
.DESCRIPTION
    依赖由 FetchContent 在配置阶段拉取。一旦 git 索要凭据、或 ssh 索要主机密钥确认
    与口令，它会停下来等人输入，而 CMake 会因此无限期挂住——表现为配置阶段毫无输出。
    设成非交互后，网络不通会立刻报错而不是卡住。
#>
function Set-GitNonInteractive
{
    $env:GIT_TERMINAL_PROMPT = '0'
    $env:GIT_SSH_COMMAND = 'ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=20'

    # 传输速率低于 1 KB/s 持续 10 秒即中止：被拦截的连接能完成握手却不再有数据。
    $env:GIT_CONFIG_COUNT = '2'
    $env:GIT_CONFIG_KEY_0 = 'http.lowSpeedLimit'
    $env:GIT_CONFIG_VALUE_0 = '1000'
    $env:GIT_CONFIG_KEY_1 = 'http.lowSpeedTime'
    $env:GIT_CONFIG_VALUE_1 = '10'
}

<#
.SYNOPSIS
    定位 vcvars64.bat。
.DESCRIPTION
    $env:CBL_VCVARS64 指向它时优先；否则用 vswhere 枚举 Visual Studio 安装，再退回
    两个常见安装根。换机器时设 CBL_VCVARS64 即可，不必改脚本。
#>
function Find-VcVars64
{
    if ($env:CBL_VCVARS64)
    {
        if (-not (Test-Path -LiteralPath $env:CBL_VCVARS64))
        {
            throw "CBL_VCVARS64 指向的文件不存在：$env:CBL_VCVARS64"
        }
        return $env:CBL_VCVARS64
    }

    $ProgramRoot = @($env:ProgramFiles, [Environment]::GetFolderPath('ProgramFilesX86')) | Where-Object { $_ } | Select-Object -First 1
    $Vswhere = [System.IO.Path]::Combine($ProgramRoot, 'Microsoft Visual Studio', 'Installer', 'vswhere.exe')

    $Candidates = @()
    if (Test-Path $Vswhere)
    {
        $InstallPaths = & $Vswhere -all -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
        foreach ($InstallPath in $InstallPaths)
        {
            $Candidates += ([System.IO.Path]::Combine($InstallPath, 'VC', 'Auxiliary', 'Build', 'vcvars64.bat'))
        }
    }

    foreach ($Root in @((Join-Path $env:ProgramFiles 'Microsoft Visual Studio'), 'D:/Program/Microsoft Visual Studio'))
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

<#
.SYNOPSIS
    把 vcvars64.bat 导出的环境变量灌进当前 PowerShell 进程。
#>
function Import-VcVarsEnvironment([string]$InVcVars)
{
    # 不写反引号转义，改用拼接，便于脚本本身被逐字阅读。
    $Lines = & cmd.exe /c ('"' + $InVcVars + '" >nul 2>&1 && set')
    foreach ($Line in $Lines)
    {
        if ($Line -match '^(?<Name>[^=]+)=(?<Value>.*)$')
        {
            Set-Item -Path ('env:' + $Matches['Name']) -Value $Matches['Value']
        }
    }
}

<#
.SYNOPSIS
    找到并导入 Visual Studio 工具链环境；找不到时抛出可读错误。
#>
function Import-VisualStudioEnvironment
{
    $VcVars = Find-VcVars64
    if (-not $VcVars)
    {
        throw '未找到 vcvars64.bat，请安装 Visual Studio BuildTools（含 C++ 生成工具），或用 $env:CBL_VCVARS64 指定。'
    }
    Write-Host "工具链: $VcVars"
    Import-VcVarsEnvironment $VcVars
    return $VcVars
}

<#
.SYNOPSIS
    走一次真实 HTTPS 请求判断可达性。
.DESCRIPTION
    只测 TCP 连通不够：被拦截的网络常常能完成三次握手，却在 TLS 或传输阶段停住——
    那正是 git 挂起的地方。
#>
function Test-HttpsReachable([string]$InUrl, [int]$InTimeoutMs)
{
    # 用 HttpWebRequest 而不是 HttpClient：Windows PowerShell 5.1 跑在 .NET Framework 上，
    # System.Net.Http 默认没有加载，直接写 [System.Net.Http.HttpClient] 会报 TypeNotFound。
    # 这个 API 在 5.1 与 7 上都可用，且同样覆盖 TLS 握手与首个响应，满足"能连上"的判定。
    $Request = [System.Net.WebRequest]::Create($InUrl)
    $Request.Method = 'HEAD'
    $Request.Timeout = $InTimeoutMs
    $Request.AllowAutoRedirect = $false
    try
    {
        $Request.GetResponse().Dispose()
        return $true
    }
    catch [System.Net.WebException]
    {
        # 能拿到 HTTP 响应（含 4xx/5xx）说明 TLS 与传输都通，只是端点返回了错。
        return ($null -ne $_.Exception.Response)
    }
    catch
    {
        return $false
    }
}

<#
.SYNOPSIS
    仓库根目录（Build/ 的上一级）。
#>
function Get-RepoRoot([string]$InScriptRoot)
{
    return (Split-Path -Parent $InScriptRoot)
}

<#
.SYNOPSIS
    预设对应的构建目录。
#>
function Get-PresetBuildDir([string]$InRepoRoot, [string]$InPreset)
{
    return (Join-Path (Join-Path $InRepoRoot 'Build/out') $InPreset)
}

<#
.SYNOPSIS
    把脚本失败时的提示统一成一句可操作的话。
#>
function Write-ScriptFailure([string]$InWhat)
{
    Write-Host ''
    Write-Host "---- $InWhat 失败 ----"
    Write-Host '排查顺序：工具链（vcvars/LLVM）→ 网络（首次配置需拉取依赖）→ 构建日志。'
}


