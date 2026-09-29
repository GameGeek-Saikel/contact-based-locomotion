# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT

<#
.SYNOPSIS
    用 LLVM clang-cl 复跑与 CI 同口径的 GNU 严格告警门禁（本地双编译器门禁的 clang 一侧）。

.DESCRIPTION
    本机 C++ 工具链在 Visual Studio BuildTools 内、不在 PATH 上，因此先由 vcvars64.bat 导入
    环境，再驱动 CMake——与兄弟脚本 Scripts/build.ps1（MSVC 门禁）完全同一条路子。

    分工：
      * Scripts/build.ps1       MSVC 门禁：/W4 /WX，跑全部测试与两个黄金哈希。
      * Scripts/build-clang.ps1 clang 门禁：clang-cl + GNU 风格严格集，覆盖 Cbl/、Test/、Bench/、Demo/Host/ 与 Demo/src。

    为什么需要单独一道：本机历史上长期只有 MSVC，GCC/clang 只在 CI 上跑，于是反复出现
    「本地全绿、CI 红」的结构性盲区（历史上三次红里两次出在 Test/、一次在 Cbl/）；
    本机补上 LLVM 23.1.2 后，这道门禁才得以下沉到本地。
    这道门禁把 GNU 严格集搬到本地：-Wall -Wextra -Wpedantic 以及
    -Wunused-const-variable / -Wignored-attributes / -Wattributes / -Wtautological-compare，
    另加 -Wtype-limits——它就是 GCC 侧 -Wextra 里的那条，也是 KernelConstraints 一直想堵的
    「std::numeric_limits 参与比较」盲区；在 clang 里它对应 -Wtautological-type-limit-compare，
    而 -Wtautological-compare 本身并**不**包含它（实测）。
    告警由 CBL_WARNINGS_AS_ERRORS=ON 在 CBL 目标上追加 /WX（clang-cl 的 /WX 即 -Werror）
    升级为错误；内核与测试目标都拿得到这组开关。

    两个必须记住的 clang-cl 细节（否则这道门禁会失真或根本起不来）：
      1. clang-cl 的 -Wall 会被驱动映射成 -Weverything（等价 /Wall），不是 GNU -Wall。
         直接写 -Wall 会把 c++98-compat、missing-prototypes 等一切告警全打开，门禁立刻被
         无关噪声淹没。因此这里用 -Xclang -Wall 把 GNU -Wall 直接交给 cc1；
         -Wextra / -Wpedantic / 各 -Wxxx 正常透传。
      2. -Werror 不能写进 CMAKE_C/CXX_FLAGS：CMake 的编译器特性探测（target_compile_features）
         在配置期用同一组 flags 编译探针，会把探针里的良性告警当成失败，报
         「no known features for CXX compiler」。因此 -Werror 由 CBL_WARNINGS_AS_ERRORS=ON
         交给 cbl_apply_base_settings 逐目标追加 /WX——既等价 -Werror，又只作用于 CBL 目标、
         不会污染 CMake 探针与第三方。

    格式化门禁不在这里：仓库的格式化基准就是本机 LLVM 23.1.2 自带的 clang-format
    （见 Scripts/format-check.ps1 与 CI 的 format 作业），与这里的 clang-cl 编译门禁共用同一套 LLVM。

.PARAMETER ClangRoot
    LLVM 安装根目录（其下有 bin\clang-cl.exe）。依次取 -ClangRoot 参数、环境变量
    CBL_CLANG_ROOT，最后退回本机回退目录 D:\Program\LLVM；换机器时设 CBL_CLANG_ROOT 即可。

    工具链里的 vcvars64.bat 同样可覆盖：$env:CBL_VCVARS64 指向它时优先使用，
    否则由 vswhere 枚举 Visual Studio 安装，再退回 D:\Program\Microsoft Visual Studio
    与 %ProgramFiles%\Microsoft Visual Studio。

.PARAMETER Action
    Configure / Build / Test / All，与 Scripts/build.ps1 同名同义。

.PARAMETER BuildDir
    构建目录；相对路径按仓库根解析。默认 Build/out/clang。

.EXAMPLE
    pwsh -File Scripts/build-clang.ps1 -Action All
    pwsh -File Scripts/build-clang.ps1 -ClangRoot 'C:\LLVM' -Action Configure
    pwsh -File Scripts/build-clang.ps1 -BuildDir Build/out/clang -Action Test
#>
[CmdletBinding()]
param(
    [string]$ClangRoot = '',

    [ValidateSet('Configure', 'Build', 'Test', 'All')]
    [string]$Action = 'All',

    [string]$BuildDir = 'Build/out/clang'
)

Set-StrictMode -Version Latest

# 门禁要「先收集诊断、最后统一判定」，因此原生命令的非零退出不在这里中断，
# 而是由每一步显式检查 $LASTEXITCODE 并记录；最后统一以非零退出码收尾。
$ErrorActionPreference = 'Continue'

# ===== 让 git 与 ssh 永不进入交互（与 build.ps1 相同）=====
#
# 依赖由 FetchContent 在配置阶段拉取；一旦 git 索要凭据、或 ssh 索要主机密钥确认与口令，
# 它会停下来等人输入，而 CMake 会因此无限期挂住。设成非交互后，网络不通会立刻报错。
$env:GIT_TERMINAL_PROMPT = '0'
$env:GIT_SSH_COMMAND = 'ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=20'
$env:GIT_CONFIG_COUNT = '2'
$env:GIT_CONFIG_KEY_0 = 'http.lowSpeedLimit'
$env:GIT_CONFIG_VALUE_0 = '1000'
$env:GIT_CONFIG_KEY_1 = 'http.lowSpeedTime'
$env:GIT_CONFIG_VALUE_1 = '10'

# ===== 与 CI / GCC 同口径的 GNU 严格告警集 =====
#
# 注意 -Wall 前面的 -Xclang：clang-cl 驱动会把 -Wall 当成 /Wall（-Weverything）处理，
# 只有经 cc1 直接传入才是 GNU -Wall。详见文件头说明。
#
# -Wtype-limits 是 GCC 的拼写，clang 会把它映射成 -Wtautological-type-limit-compare。
# 它必须单列：实测 -Wtautological-compare 与 GNU -Wall / -Wextra 都不会打开这条，
# 只有 -Wtype-limits / -Weverything 会——而它正是 Test/ 与 Cbl/ 出现过的类型范围红点。
$StrictWarningFlags = @(
    '-Xclang', '-Wall',
    '-Wextra',
    '-Wpedantic',
    '-Wunused-const-variable',
    '-Wignored-attributes',
    '-Wattributes',
    '-Wtautological-compare',
    '-Wtype-limits'
)

function Find-VcVars64
{
    # 显式覆盖：$env:CBL_VCVARS64 指向 vcvars64.bat 时优先用它。
    # 下面枚举的安装位置都是回退：换机器或装在非默认目录时，不必改脚本。
    if ($env:CBL_VCVARS64)
    {
        if (-not (Test-Path -LiteralPath $env:CBL_VCVARS64))
        {
            throw "CBL_VCVARS64 指向的文件不存在：$env:CBL_VCVARS64"
        }
        return $env:CBL_VCVARS64
    }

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

function Find-Ninja([string]$InVsRoot)
{
    # 先看 PATH（vcvars64.bat 通常已把 VS 自带的 Ninja 目录加进去），
    # 找不到再从 VS 安装树的已知位置取，最后才报错。
    $OnPath = Get-Command 'ninja' -ErrorAction SilentlyContinue
    if ($OnPath)
    {
        return $OnPath.Source
    }
    if ($InVsRoot)
    {
        $Candidate = Join-Path $InVsRoot 'Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja\ninja.exe'
        if (Test-Path $Candidate)
        {
            return $Candidate
        }
    }
    return $null
}

function Find-VsClangCl([string]$InVsRoot)
{
    # CMake 的 -T ClangCL 要求 VS 装了「C++ Clang tools for Windows」组件；
    # 该组件会把 clang-cl.exe 放到 VC\Tools\Llvm 下。没装就返回 $null，改走 Ninja。
    if (-not $InVsRoot)
    {
        return $null
    }
    foreach ($Relative in @('VC\Tools\Llvm\x64\bin\clang-cl.exe', 'VC\Tools\Llvm\bin\clang-cl.exe'))
    {
        $Candidate = Join-Path $InVsRoot $Relative
        if (Test-Path $Candidate)
        {
            return $Candidate
        }
    }
    return $null
}

function Get-VsGeneratorName([string]$InVsRoot)
{
    # 把 VS 安装树里的主版本号映射成 CMake 的 Visual Studio 生成器名。
    if (-not $InVsRoot)
    {
        return $null
    }
    $Marker = 'Microsoft Visual Studio'
    $Index = $InVsRoot.IndexOf($Marker)
    if ($Index -lt 0)
    {
        return $null
    }
    $Rest = $InVsRoot.Substring($Index + $Marker.Length).TrimStart([char[]]@('\', '/'))
    $Segments = $Rest -split '[\\/]'
    if ($Segments.Count -lt 1)
    {
        return $null
    }
    switch ($Segments[0])
    {
        '17' { return 'Visual Studio 17 2022' }
        '18' { return 'Visual Studio 18 2026' }
        default { return $null }
    }
}

function Test-HttpsReachable([string]$InUrl, [int]$InTimeoutMs)
{
    # 走一次真实 HTTPS 请求：被拦截的网络往往能完成 TCP 握手却在 TLS / 传输阶段停住，
    # 那正是 git 挂起的地方。HttpClient 的 Timeout 能真正按时间中断。
    $Handler = [System.Net.Http.HttpClientHandler]::new()
    $Client = [System.Net.Http.HttpClient]::new($Handler)
    $Client.Timeout = [TimeSpan]::FromMilliseconds($InTimeoutMs)
    try
    {
        $Response = $Client.GetAsync($InUrl).GetAwaiter().GetResult()
        return $Response.IsSuccessStatusCode
    }
    catch
    {
        return $false
    }
    finally
    {
        $Client.Dispose()
        $Handler.Dispose()
    }
}

function Get-DiagnosticClass([string]$InLine)
{
    # 编译诊断行形如：<路径>(行,列): error|warning: <文本> [-Wxxx]
    # 按路径把 CBL 自研源码与第三方 / 生成代码分开：门禁只对前者负责。
    #
    # 判定顺序不能颠倒：先排掉第三方与生成代码（_deps 里的拉取副本、Demo/glad 里生成出来的
    # 加载器），再把自研目录归入 Cbl。Demo/src 与 Demo/Host 同样是自研源码：本门禁以
    # CBL_BUILD_DEMO=ON 配置（Demo 只编译不运行，编译期才是它产生告警的阶段），它们的告警
    # 必须计入门禁，而不是落进「其他」里被无声忽略。
    $Normalized = $InLine -replace '/', '\'
    if (($Normalized -match '\\_deps\\') -or ($Normalized -match '\\Demo\\glad\\'))
    {
        return 'ThirdParty'
    }
    if (($Normalized -match '\\Cbl\\') -or ($Normalized -match '\\Test\\') -or
        ($Normalized -match '\\Bench\\') -or ($Normalized -match '\\Demo\\Host\\') -or
        ($Normalized -match '\\Demo\\src\\'))
    {
        return 'Cbl'
    }
    return 'Other'
}

function Select-Diagnostics([object[]]$InLines)
{
    # 只保留真正的编译 / 链接诊断，并按文本去重，避免同一告警在并行构建里刷成几十条。
    $Seen = @{}
    $Result = New-Object System.Collections.Generic.List[object]
    foreach ($Line in $InLines)
    {
        $Text = $Line.ToString().Trim()
        if (($Text -notmatch '(error|warning)\s*:') -or ($Text -match 'ninja: build stopped'))
        {
            continue
        }
        if ($Text -match '^\s*\d+\s*-\s')
        {
            # ctest 的失败清单行，不是编译诊断。
            continue
        }
        if ($Seen.ContainsKey($Text))
        {
            continue
        }
        $Seen[$Text] = $true
        $Result.Add([pscustomobject]@{ Text = $Text; Class = (Get-DiagnosticClass $Text) })
    }
    return $Result
}

function Show-Diagnostics([string]$InTitle, [object[]]$InDiagnostics)
{
    $Cbl = @($InDiagnostics | Where-Object { $_.Class -eq 'Cbl' })
    $ThirdParty = @($InDiagnostics | Where-Object { $_.Class -eq 'ThirdParty' })
    $Other = @($InDiagnostics | Where-Object { $_.Class -eq 'Other' })

    Write-Host ''
    Write-Host ('===== ' + $InTitle + ' =====')
    Write-Host ('  CBL 目标（Cbl/、Test/、Bench/、Demo/Host/、Demo/src）新发现告警/错误：' + $Cbl.Count + ' 条')
    foreach ($Item in $Cbl)
    {
        Write-Host ('    ' + $Item.Text)
    }
    if ($Cbl.Count -eq 0)
    {
        Write-Host '    （0 条新告警）'
    }
    Write-Host ('  第三方 / 生成代码：' + $ThirdParty.Count + ' 条（仅信息，不计入门禁判定）')
    foreach ($Item in $ThirdParty)
    {
        Write-Host ('    ' + $Item.Text)
    }
    if ($Other.Count -gt 0)
    {
        Write-Host ('  其他（链接器 / CMake）：' + $Other.Count + ' 条')
        foreach ($Item in $Other)
        {
            Write-Host ('    ' + $Item.Text)
        }
    }
    return $Cbl.Count
}

# ===== 参数解析与校验 =====

$RepoRoot = Split-Path -Parent $PSScriptRoot

if ([System.IO.Path]::IsPathRooted($BuildDir))
{
    $BuildDirFull = $BuildDir
}
else
{
    $BuildDirFull = Join-Path $RepoRoot $BuildDir
}

if (-not $ClangRoot)
{
    $ClangRoot = $env:CBL_CLANG_ROOT
}
if (-not $ClangRoot)
{
    $ClangRoot = 'D:\Program\LLVM'
}
if (-not (Test-Path -LiteralPath $ClangRoot))
{
    throw ('clang 根目录不存在：{0}。用 -ClangRoot 或环境变量 CBL_CLANG_ROOT 指定 LLVM 安装目录。' -f $ClangRoot)
}
$ClangExe = Join-Path $ClangRoot 'bin\clang-cl.exe'
if (-not (Test-Path -LiteralPath $ClangExe))
{
    throw ('未找到 {0}。请确认 -ClangRoot 指向 LLVM 安装根目录。' -f $ClangExe)
}
# CMake 的 -D 参数用正斜杠更稳妥（反斜杠会被当成转义）。
$ClangExeArg = $ClangExe -replace '\\', '/'

$VcVars = Find-VcVars64
if (-not $VcVars)
{
    throw '未找到 vcvars64.bat，请安装 Visual Studio BuildTools（含 C++ 生成工具）。'
}
Import-VcVarsEnvironment $VcVars

if (-not (Get-Command 'cmake' -ErrorAction SilentlyContinue))
{
    throw '导入 Visual Studio 环境后仍找不到 cmake，请确认 BuildTools 含 CMake 组件。'
}

# VS 安装根：...\<VS>\BuildTools\VC\Auxiliary\Build\vcvars64.bat 往上四层。
$VsRoot = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $VcVars)))

$ClangVersion = ((& $ClangExe --version) | Select-Object -First 1)

# ===== 生成器 / 工具链选择 =====

$GeneratorArgs = @()
$BuildConfigArgs = @()
$TestConfigArgs = @()
$ToolchainDescription = ''

$VsClangCl = Find-VsClangCl $VsRoot
$VsGenerator = Get-VsGeneratorName $VsRoot

if ($VsClangCl -and $VsGenerator)
{
    # 首选路径：VS 自带 ClangCL 工具集。注意此处用的是 VS 捆绑的 clang，不受 -ClangRoot 约束。
    $GeneratorArgs = @('-G', $VsGenerator, '-A', 'x64', '-T', 'ClangCL')
    $BuildConfigArgs = @('--config', 'RelWithDebInfo')
    $TestConfigArgs = @('-C', 'RelWithDebInfo')
    $ToolchainDescription = ('Visual Studio 生成器 + -T ClangCL（VS 捆绑 clang-cl：{0}）' -f $VsClangCl)
}
else
{
    # 回退路径（本机即此路）：Ninja + 显式指定 clang-cl。
    $Ninja = Find-Ninja $VsRoot
    if (-not $Ninja)
    {
        throw '未找到 ninja.exe（PATH 与 VS 自带位置都没有）。请安装 Ninja，或用 VS 安装器补装 ClangCL 工具集。'
    }
    $GeneratorArgs = @(
        '-G', 'Ninja',
        ('-DCMAKE_MAKE_PROGRAM=' + ($Ninja -replace '\\', '/')),
        ('-DCMAKE_C_COMPILER=' + $ClangExeArg),
        ('-DCMAKE_CXX_COMPILER=' + $ClangExeArg)
    )
    if ($VsClangCl)
    {
        $ToolchainDescription = 'Ninja + 显式 clang-cl（VS ClangCL 已装，但 VS 主版本无法映射成 CMake 生成器名）'
    }
    else
    {
        $ToolchainDescription = 'Ninja + 显式 clang-cl（VS 未安装 ClangCL 工具集，-T ClangCL 不可用）'
    }
}

$EffectiveFlags = ($StrictWarningFlags -join ' ')

Write-Host ('仓库根：      ' + $RepoRoot)
Write-Host ('clang-cl：    ' + $ClangExe)
Write-Host ('clang 版本：  ' + $ClangVersion)
Write-Host ('生成器：      ' + $ToolchainDescription)
Write-Host ('构建目录：    ' + $BuildDirFull)
Write-Host ('严格告警集：  ' + $EffectiveFlags)
Write-Host '-Werror 等价：CBL_WARNINGS_AS_ERRORS=ON ⇒ CBL 目标追加 /WX（clang-cl 的 /WX 即 -Werror）'

New-Item -ItemType Directory -Force -Path $BuildDirFull | Out-Null
$ConfigureLog = Join-Path $BuildDirFull 'clang-gate-configure.log'
$BuildLog = Join-Path $BuildDirFull 'clang-gate-build.log'
$TestLog = Join-Path $BuildDirFull 'clang-gate-ctest.log'

$ConfigureOk = $true
$BuildOk = $true
$TestOk = $true
$ConfigureDiagnostics = @()
$BuildDiagnostics = @()
$CtestSummary = ''
$CtestFailures = @()

Push-Location $RepoRoot
try
{
    if ($Action -in @('Configure', 'All'))
    {
        if (-not (Test-Path (Join-Path $BuildDirFull 'CMakeCache.txt')))
        {
            Write-Host '提示: 首次配置需要联网拉取 GoogleTest 与 Demo 依赖（SDL3、glm、cgltf、stb、ImGui）。若 HTTPS 到 GitHub 不可达，先用 MSVC 侧依赖缓存或改走 SSH。'
            if (-not (Test-HttpsReachable 'https://github.com' 5000))
            {
                throw '无法连接 github.com:443。本机 HTTPS 到 GitHub 不可达，而 clang 构建目录首次配置需要拉取 GoogleTest 与 Demo 依赖。'
            }
        }

        Write-Host ''
        Write-Host '===== CONFIGURE（clang）====='
        $ConfigureArgs = @('-S', $RepoRoot, '-B', $BuildDirFull) + $GeneratorArgs + @(
            '-DCMAKE_BUILD_TYPE=RelWithDebInfo',
            ('-DCMAKE_C_FLAGS=' + $EffectiveFlags),
            ('-DCMAKE_CXX_FLAGS=' + $EffectiveFlags),
            '-DCBL_BUILD_DEMO=ON',
            '-DCBL_BUILD_TESTS=ON',
            '-DCBL_BUILD_BENCH=ON',
            '-DCBL_WARNINGS_AS_ERRORS=ON',
            '-DCMAKE_EXPORT_COMPILE_COMMANDS=ON'
        )
        $ConfigureLines = @(& cmake @ConfigureArgs 2>&1 | ForEach-Object { $_.ToString() })
        $ConfigureExit = $LASTEXITCODE
        Set-Content -LiteralPath $ConfigureLog -Value $ConfigureLines -Encoding utf8
        $ConfigureLines | ForEach-Object { Write-Host $_ }
        $ConfigureDiagnostics = @(Select-Diagnostics $ConfigureLines)
        if ($ConfigureExit -ne 0)
        {
            $ConfigureOk = $false
            Write-Host ('CMake 配置失败（exit=' + $ConfigureExit + '）。')
        }
        else
        {
            Write-Host 'CMake 配置成功。'
        }
    }

    if ($Action -in @('Build', 'All'))
    {
        if (-not $ConfigureOk)
        {
            $BuildOk = $false
            Write-Host '跳过 BUILD：配置未成功。'
        }
        else
        {
            Write-Host ''
            Write-Host '===== BUILD（clang）====='
            $BuildLines = @(& cmake --build $BuildDirFull @BuildConfigArgs 2>&1 | ForEach-Object { $_.ToString() })
            $BuildExit = $LASTEXITCODE
            Set-Content -LiteralPath $BuildLog -Value $BuildLines -Encoding utf8
            $BuildLines | ForEach-Object { Write-Host $_ }
            $BuildDiagnostics = @(Select-Diagnostics $BuildLines)
            if ($BuildExit -ne 0)
            {
                $BuildOk = $false
                Write-Host ('CMake 构建失败（exit=' + $BuildExit + '）。')
            }
            else
            {
                Write-Host 'CMake 构建成功。'
            }
        }
    }

    if ($Action -in @('Test', 'All'))
    {
        if (-not $BuildOk)
        {
            $TestOk = $false
            Write-Host '跳过 TEST：构建未成功。'
        }
        elseif (-not (Get-Command 'ctest' -ErrorAction SilentlyContinue))
        {
            $TestOk = $false
            Write-Host '找不到 ctest：请确认 BuildTools 含 CMake 组件。'
        }
        else
        {
            Write-Host ''
            Write-Host '===== TEST（clang）====='
            $TestLines = @(& ctest --test-dir $BuildDirFull --output-on-failure @TestConfigArgs 2>&1 | ForEach-Object { $_.ToString() })
            $TestExit = $LASTEXITCODE
            Set-Content -LiteralPath $TestLog -Value $TestLines -Encoding utf8
            $TestLines | ForEach-Object { Write-Host $_ }
            $CtestSummary = (($TestLines | Select-String -Pattern 'tests passed|tests failed' | Select-Object -First 1) | ForEach-Object { $_.ToString().Trim() })
            $CtestFailures = @($TestLines | Select-String -Pattern '\((Failed|Timeout|Not Run|Subprocess aborted)\)' | ForEach-Object { $_.ToString().Trim() })
            if ($TestExit -ne 0)
            {
                $TestOk = $false
                Write-Host ('ctest 失败（exit=' + $TestExit + '）。')
            }
            else
            {
                Write-Host 'ctest 通过。'
            }
        }
    }
}
finally
{
    Pop-Location
}

# ===== 汇总 =====

$AllDiagnostics = @($ConfigureDiagnostics) + @($BuildDiagnostics)
$CblDiagnosticCount = Show-Diagnostics 'CLANG 门禁诊断汇总（本次 clang 构建）' $AllDiagnostics

$ConfigureState = '成功'
if (-not $ConfigureOk) { $ConfigureState = '失败' }
$BuildState = '成功'
if (-not $BuildOk) { $BuildState = '失败' }
$TestState = '通过'
if (-not $TestOk) { $TestState = '失败' }
$TestSummaryText = ''
if ($CtestSummary) { $TestSummaryText = '（' + $CtestSummary + '）' }

Write-Host ''
Write-Host '===== 门禁结果 ====='
Write-Host ('  clang-cl 版本   : ' + $ClangVersion)
Write-Host ('  生成器 / 工具链 : ' + $ToolchainDescription)
Write-Host ('  配置            : ' + $ConfigureState)
Write-Host ('  构建            : ' + $BuildState)
Write-Host ('  ctest           : ' + $TestState + $TestSummaryText)
if ($CtestFailures.Count -gt 0)
{
    Write-Host '  ctest 失败用例   :'
    foreach ($Failure in $CtestFailures)
    {
        Write-Host ('    ' + $Failure)
    }
}
if ($CblDiagnosticCount -eq 0)
{
    Write-Host '  CBL 新告警       : 0 条新告警'
}
else
{
    Write-Host ('  CBL 新告警       : ' + $CblDiagnosticCount + ' 条（见上）')
}
Write-Host '  诊断日志         :'
Write-Host ('    ' + $ConfigureLog)
Write-Host ('    ' + $BuildLog)
Write-Host ('    ' + $TestLog)

if ((-not $ConfigureOk) -or (-not $BuildOk) -or (-not $TestOk))
{
    Write-Host ''
    Write-Host 'clang 门禁失败。'
    exit 1
}

Write-Host ''
Write-Host 'clang 门禁通过。'
