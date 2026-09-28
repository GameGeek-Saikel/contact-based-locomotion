# tools/

本目录预留给**可独立构建或运行的工具程序**——例如 CBL 路线图 M4 阶段需要的 LDF
烘焙、检查与编辑程序。

构建与运行脚本不放在这里，它们在 [`../scripts/`](../scripts/)：

| 目录 | 内容 |
|---|---|
| `scripts/` | 围绕本仓库的构建与启动包装脚本（`build.cmd`、`build.ps1`、`build-clang.ps1`、`format-check.ps1`、`lint-source-patterns.ps1`、`run-demo.cmd`） |
| `tools/` | 有独立价值的工具程序，可被单独构建、安装或发布 |

这样区分是为了避免以后看到 `tools/foo` 时分不清它是「要编译的程序」还是「一行启动命令」。

## 脚本入口与可覆盖的环境变量

| 脚本 | 作用 | 环境变量 |
|---|---|---|
| `scripts/build.ps1` | MSVC 门禁：配置、构建、测试 | `CBL_VCVARS64`：`vcvars64.bat` 的完整路径 |
| `scripts/build-clang.ps1` | clang-cl 门禁：GNU 风格严格告警集 | `CBL_VCVARS64`、`CBL_CLANG_ROOT`：LLVM 安装根目录 |
| `scripts/format-check.ps1` | clang-format 门禁（基准 LLVM 23.1.2） | `CBL_CLANG_ROOT` |
| `scripts/lint-source-patterns.ps1` | 源码模式扫描（`[[nodiscard]] void`、死常量） | — |

脚本里的 `D:\Program\...` 路径都是本机回退，不是唯一入口：工具链位置先查环境变量，
再查 `vswhere` / 常规安装目录，最后才落到这些回退路径。换机器时优先设环境变量，
或在命令行上用 `-ClangRoot`、`-ClangFormat`、`-BuildDir` 显式指定。

## 受检文件集的口径

`scripts/format-check.ps1`、`scripts/lint-source-patterns.ps1` 与
[`.github/workflows/ci.yml`](../.github/workflows/ci.yml) 的 format 作业各自持有一份
「目录清单 + 扩展名清单」，三处必须逐字一致（当前是 `core/include`、`core/src`、`test`、
`demo/src`、`host`、`bench` 与 `.h`、`.hpp`、`.cpp`、`.c`）。改动其中任何一处都要同步
另外两处，否则会出现「本地过、CI 炸」的盲区：CI 的 format 作业会逐目录、逐扩展名断言，
某一处漏掉时直接判定失败。
