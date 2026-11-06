# Build

构建系统辅助目录：**脚本、CMake 模块与全部生成物**都在这里。

顶层 `CMakeLists.txt` 与 `CMakePresets.json` 在**仓库根**——CMake 的约定是「源码根 = 顶层项目文件所在目录」，
预置也只从当前目录发现；把入口放进本目录会让 `cmake --preset`、IDE 与 `FetchContent` 消费方全部多绕一步。

目录分工：

| 位置 | 内容 |
|---|---|
| 仓库根 `CMakeLists.txt` / `CMakePresets.json` | 工程入口与配置变体 |
| `Build/CMake/` | `CBLHelpers.cmake`、`CBLDependencies.cmake`、包配置模板、内核约束检查 |
| `Build/lib/CblToolchain.bat` | 批处理层共享例程（工具链解析、git 非交互、网络预检） |
| `Build/tools/ual_inventory.py` | UAL 动画库清单生成（资产侧） |
| `Build/tools/lint_source_patterns.py` | 源码模式扫描规则（跨平台，ctest 的 `SourcePatterns`） |
| `Build/*.bat` | 构建、门禁、运行入口（Windows 原生批处理） |
| `Build/out/<preset>/` | 生成物，已忽略 |

## 快速开始

六支脚本，各管一件事：

| 脚本 | 作用 |
|---|---|
| `run-demo.bat` | 启动器：菜单 / 直接选模式 / 动画自检 |
| `cbl.bat` | 构建、测试、门禁、格式、扫描、产物检查的统一入口 |
| `build.bat` | 配置 + 构建 + 测试（MSVC） |
| `build-clang.bat` | clang-cl 严格告警门禁 |
| `format-check.bat` | clang-format 检查（`-Fix` 就地格式化） |
| `lint-source-patterns.bat` | 源码模式扫描入口（实现是 `tools/lint_source_patterns.py`） |

~~~bat
rem 最常用：双击这一个，出菜单选模式
Build\run-demo.bat

rem 或者直接指定
Build\run-demo.bat -Mode animation
Build\run-demo.bat -Mode physics -Headless --frames 600
Build\run-demo.bat -Check                 rem 动画自检：7 项探针 + 截图
~~~

构建与门禁：

~~~bat
Build\cbl.bat -Task all
Build\cbl.bat -Task gate
Build\cbl.bat -Task format -Fix
Build\cbl.bat -Task lint
Build\cbl.bat -Task artifacts   rem 确认没有构建产物被提交
Build\cbl.bat -Task anim        rem 等价于 run-demo.bat -Check
Build\cbl.bat -Task run -Mode animation   rem 脚本化启动
~~~

## 批处理约定

- 入口是 Windows 原生 `.bat`：不经过 PowerShell 执行策略，也不依赖 `pwsh` 已安装。
- 批处理文件按 `.gitattributes` 以 **CRLF** 检出；内容本身是 UTF-8（无 BOM），开头
  `chcp 65001` 把控制台切到 UTF-8，中文输出在 Windows 10/11 上正常显示。
- 参数一律 `-Name value` 形式，与旧 PowerShell 入口同名同义；`-NoPause` 关闭结束等待，
  其余未识别参数原样转给 Demo（例如 `--frames 600`）。
- `lib/CblToolchain.bat` 只放共享例程（`call ... :函数名`），它不写 `setlocal`：
  工具链环境必须留在调用方作用域里。
- 源码模式扫描的规则实现是跨平台的 `tools/lint_source_patterns.py`（CTest 的
  `SourcePatterns` 在 Linux/macOS 上也跑它）；`lint-source-patterns.bat` 与
  `cbl.bat -Task lint` 只是 Windows 入口，按 `CBL_PYTHON` → `python` → `py -3` 找解释器。

无参数启动（双击）时，脚本结束会停在"按任意键关闭窗口"，避免报错信息随窗口消失；
带 `-NoPause` 或传了参数则不等待，自动化调用不受影响。

## 手动 CMake（在仓库根）

~~~bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
~~~

生成目录：`Build/out/dev`、`Build/out/debug`、`Build/out/release`。

## 首次配置与网络

首次配置需要拉取 SDL3 / glm / cgltf / stb / ImGui / GoogleTest / CNL / xxHash。
HTTPS 到 GitHub 不可达时：`Build\build.bat -Action All -SshGit`。
依赖已在本地缓存、只需离线配置时，可加 `-DFETCHCONTENT_FULLY_DISCONNECTED=ON`。
