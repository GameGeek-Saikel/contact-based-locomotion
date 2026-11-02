# Build

构建系统辅助目录：**脚本、CMake 模块与全部生成物**都在这里。

顶层 `CMakeLists.txt` 与 `CMakePresets.json` 在**仓库根**——CMake 的约定是「源码根 = 顶层项目文件所在目录」，
预置也只从当前目录发现；把入口放进本目录会让 `cmake --preset`、IDE 与 `FetchContent` 消费方全部多绕一步。

目录分工：

| 位置 | 内容 |
|---|---|
| 仓库根 `CMakeLists.txt` / `CMakePresets.json` | 工程入口与配置变体 |
| `Build/CMake/` | `CBLHelpers.cmake`、`CBLDependencies.cmake`、包配置模板、内核约束检查 |
| `Build/lib/CblToolchain.ps1` | 脚本层共享实现（工具链解析、git 非交互、网络预检） |
| `Build/tools/ual_inventory.py` | UAL 动画库清单生成（资产侧） |
| `Build/*.ps1` | 构建、门禁、运行入口（只有 PowerShell，没有 .cmd） |
| `Build/out/<preset>/` | 生成物，已忽略 |

## 快速开始

六支脚本，各管一件事：

| 脚本 | 作用 |
|---|---|
| `run-demo.ps1` | 启动器：菜单 / 直接选模式 / 动画自检 |
| `cbl.ps1` | 构建、测试、门禁、格式、扫描、产物检查的统一入口 |
| `build.ps1` | 配置 + 构建 + 测试（MSVC） |
| `build-clang.ps1` | clang-cl 严格告警门禁 |
| `format-check.ps1` | clang-format 检查（`-Fix` 就地格式化） |
| `lint-source-patterns.ps1` | 源码模式扫描（也是 ctest 的 `SourcePatterns`） |

~~~powershell
# 最常用：双击这一个，出菜单选模式
Build\run-demo.ps1

# 或者直接指定
Build\run-demo.ps1 -Mode animation
Build\run-demo.ps1 -Mode physics -Headless --frames 600
Build\run-demo.ps1 -Check                 # 动画自检：6 项探针 + 截图
~~~

构建与门禁：

~~~powershell
pwsh -NoProfile -File Build\cbl.ps1 -Task all
pwsh -NoProfile -File Build\cbl.ps1 -Task gate
pwsh -NoProfile -File Build\cbl.ps1 -Task format -Fix
pwsh -NoProfile -File Build\cbl.ps1 -Task lint
pwsh -NoProfile -File Build\cbl.ps1 -Task artifacts   # 确认没有构建产物被提交
pwsh -NoProfile -File Build\cbl.ps1 -Task anim        # 等价于 run-demo.ps1 -Check
pwsh -NoProfile -File Build\cbl.ps1 -Task run -Mode animation   # 脚本化启动
~~~

脚本在 `$ErrorActionPreference = 'Stop'` 的同时把
`$PSNativeCommandUseErrorActionPreference` 设为 `$false`：PS 7.3+ 会把原生命令写往 stderr 的
进度与告警当成错误，否则一次正常的 `cmake`/`git` 输出就能中断构建。

## 运行时：自动切到 PowerShell 7

双击 `.ps1` 时启动的是 **Windows PowerShell 5.1**——这个版本改不了。所以入口脚本自己接管：
检测到 5.1 就用 `pwsh`（PowerShell 7）重新执行自身，子进程共用当前控制台，输出照常可见，
退出码原样传回。没有安装 pwsh 时退回 5.1 继续执行（脚本本身也兼容）。

~~~powershell
# 双击 Build\cbl.ps1，或命令行里任意一种写法，行为一致
powershell -File Build\cbl.ps1 -Task all
pwsh      -NoProfile -File Build\cbl.ps1 -Task all
~~~

无参数启动（双击）时，脚本结束会停在"按任意键关闭窗口"，避免报错信息随窗口消失；
带 `-NoPause` 或传了参数则不等待，自动化调用不受影响。

### 若 5.1 报 `not digitally signed`

那不是执行策略，而是文件被贴了低完整性标签（`icacls Build\build.ps1 | Select-String 'Mandatory'`
有输出即中招）。Windows PowerShell 5.1 把低完整性文件判为不可信。免管理员修法——同卷
`Move-Item` 保留安全描述符，从普通目录移回来即可洗掉标签：

~~~powershell
# 暂存目录必须与仓库同卷：跨卷的 Move-Item 等于复制，会重新继承目标目录的标签。
$stage = Join-Path (Split-Path -Parent (Get-Location)) "_cbl_stage"; New-Item -ItemType Directory $stage -Force | Out-Null
Get-ChildItem Build -Recurse -Filter *.ps1 | Where-Object { $_.FullName -notmatch 'out' } | ForEach-Object {
    $tmp = Join-Path $stage $_.Name
    Copy-Item $_.FullName $tmp -Force; Remove-Item $_.FullName -Force; Move-Item $tmp $_.FullName -Force
}
~~~

`Build/` 目录本身的标签仍在，**新建**的脚本会再次继承它；彻底消除需管理员执行
`icacls "<仓库根>\Build" /setintegritylevel (OI)(CI)Medium`。

## 手动 CMake（在仓库根）

~~~bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
~~~

生成目录：`Build/out/dev`、`Build/out/debug`、`Build/out/release`。

## 首次配置与网络

首次配置需要拉取 SDL3 / glm / cgltf / stb / ImGui / GoogleTest / CNL / xxHash。
HTTPS 到 GitHub 不可达时：`Build\build.ps1 -Action All -SshGit`。
依赖已在本地缓存、只需离线配置时，可加 `-DFETCHCONTENT_FULLY_DISCONNECTED=ON`。