# 构建门禁

> **适用范围**：提交前必须在本机跑通的编译、格式化与消毒器门禁，以及它们的已知坑。
> **权威性**：说明性——门禁脚本是权威实现；本文只说明口径、版本基线与坑。
> **状态**：三条本地门禁（MSVC、clang-cl、格式化）与 CI 的 sanitizers 作业均已接入。
> **最后核对**：2026-09-28，对照 `Scripts/`、`.github/workflows/ci.yml` 与 `CMake/CBLHelpers.cmake`。
> **相关文档**：测试与验收 [Testing.md](Testing.md)、依赖白名单 [Dependencies.md](Dependencies.md)。
> **维护约定**：门禁版本基线（LLVM 版本、PyPI 包版本）变化时必须同时更新本文与脚本注释。

## 1. 为什么本地要两条编译门禁

CI 的 `tests` 作业在 ubuntu / windows / macos 上分别用 GCC、clang 与 MSVC 构建，而本机历史上长期只有 MSVC，
于是「本地 MSVC 全绿、CI 的 GCC/clang 变红」反复出现（历史上三次里两次出在 `Test/`、一次在 `Cbl/`）。
本机补上 LLVM 23.1.2 之后，clang 门禁得以下沉到本地。因此**推送前三条都要跑**：

| 门禁 | 命令 | 编译器 / 告警口径 | 构建目录与覆盖 |
|---|---|---|---|
| MSVC | `pwsh -File Scripts/build.ps1 -Action All` | MSVC `/W4 /WX` | `Build/out/dev`，全部测试 + 两个黄金哈希 |
| clang | `pwsh -File Scripts/build-clang.ps1 -Action All` | `clang-cl` + GNU 严格集 | `Build/out/clang`，`Cbl/` + `Test/` + `Bench/` + `Demo/` |
| 格式化 | `pwsh -File Scripts/format-check.ps1` | clang-format 23.1.2（版本必须精确匹配） | `Cbl`、`Test`、`Demo/src`、`Demo/Host`、`Bench` |

受检文件集由三处共同定义——`Scripts/format-check.ps1`、`Scripts/lint-source-patterns.ps1` 与
[`.github/workflows/ci.yml`](../.github/workflows/ci.yml) 的 format 作业，各自持有一份「目录清单 +
扩展名清单」，**三处必须逐字一致**。CI 的 format 作业会逐目录、逐扩展名断言，改动一处而漏掉另外
两处就会出现「本地过、CI 炸」的盲区，因此同步是硬要求。

### 1.1 clang 门禁

`Scripts/build-clang.ps1` 与本机 LLVM **23.1.2**（默认 `D:\Program\LLVM`，可用 `-ClangRoot` 或环境变量
`CBL_CLANG_ROOT` 指定，PATH 上没有它）配合使用：它复用 `build.ps1` 的 vcvars64 环境导入，
优先尝试 VS 自带的 `-T ClangCL` 工具集，未安装时退回 **Ninja + 显式 `-DCMAKE_C/CXX_COMPILER=<root>/bin/clang-cl.exe`**。

配置固定为 `-DCBL_BUILD_DEMO=ON -DCBL_BUILD_TESTS=ON -DCBL_BUILD_BENCH=ON`。Demo 只编译、不运行——
门禁与托管运行器都没有 GPU 上下文，而告警产生在编译期，因此 Demo 必须参与本门禁。运行时另有 MSVC 侧
与 CI 的 `Compile demo` 作业覆盖。GNU 严格集显式加进 `CMAKE_C/CXX_FLAGS`：

```text
-Wall -Wextra -Wpedantic -Wunused-const-variable -Wignored-attributes -Wattributes
-Wtautological-compare -Wtype-limits
```

其中 `-Wtype-limits` 是额外补上的一条：它对应 GCC `-Wextra` 里的同名检查，
也就是静态约束检查一直想堵的「`std::numeric_limits` 参与比较」盲区；在 clang 里它映射成
`-Wtautological-type-limit-compare`，而 `-Wtautological-compare` 与 GNU `-Wall` / `-Wextra`
都**不**包含它（实测），因此必须单列。

脚本结束时会打印 clang-cl 版本、生成器选择、配置 / 构建结果、ctest 总数与结果，
以及本次 clang 构建新发现的所有告警 / 错误（按 CBL 目标与第三方分开；没有就打印「0 条新告警」）。

### 1.2 格式化门禁的版本纪律

权威配置是仓库根目录的 `.clang-format`，而不同 clang-format 版本会给出不同排版结果，
因此**全项目统一使用本机 LLVM 的 clang-format 23.1.2**。脚本找不到该版本、或版本不是 23.1.2 时直接报错，
**不回退到任何 IDE 内置副本**，也不使用 pip 安装的 clang-format（临时排查可用 `-AllowAnyVersion`）。

CI 的 `format` 作业与本地共用同一基线：CI 取 PyPI 的 `clang-format==23.1.1`（PyPI 没有 23.1.2 的 wheel）；
已本地验证 23.1.1 与 23.1.2 对当前受检文件的输出（`-output-replacements-xml` 与完整排版）逐字节相同。
CI 用 `git ls-files 'Cbl' 'Test' 'Demo/src' 'Demo/Host' 'Bench'` 取文件集，
**第三方源码（`ThirdParty/`、`Demo/ThirdParty/`）不参与格式化**。受检文件数由脚本与 CI 各自打印，
不在文档里写死——它会随代码增长。

## 2. 消毒器门禁

CI 的 `sanitizers` 作业在 ubuntu 上用 `-fsanitize=address,undefined -fno-omit-frame-pointer -g`
构建并跑内核测试，配置为 `-DCMAKE_BUILD_TYPE=Debug -DCBL_BUILD_DEMO=OFF -DCBL_BUILD_TESTS=ON`。
内存错误与未定义行为交给工具判定；内核自身关闭异常，宿主侧测试目标仍保留异常模型。

**定点左移的处理**：`FixedIntegrator` 把规范化位置放大到工位刻度时用**乘法**而不是带符号左移。
C++20 已经把负值左移定义为乘 2 的幂，但 UBSan 的 `shift-base` 检查仍会报负值左移；
改用乘法后该门禁不再有这类噪声。

## 3. 已知的坑

| 坑 | 现象 | 处理 |
|---|---|---|
| clang-cl 的 `-Wall` | 等价于 `/Wall`（= `-Weverything`），告警爆炸 | 必须写成 `-Xclang -Wall` 才是 GNU `-Wall` |
| `-Werror` 放进 `CMAKE_C/CXX_FLAGS` | 配置期编译器特性探针误判（`no known features for CXX compiler`） | 由 `/WX` 逐目标提供，见 `CBL_WARNINGS_AS_ERRORS` |
| C 编译单元用 C++ 专属开关 | MSVC 报 D9002，配合 `/WX` 直接失败 | C 烟雾测试是独立小目标，只加 C 侧需要的开关（`Test/CMakeLists.txt`） |
| 负值左移 | UBSan `shift-base` 报错 | 定点放大用乘法，见 §2 |
| 本机没有 `ctest` 在 PATH | `ctest` 无法识别 | 用 CMake 官方发行版的 `ctest`，或用 `ctest --preset dev` |
| 格式化版本漂移 | 同一文件在不同版本下排版不同 | 门禁版本精确固定为 23.1.2（CI 23.1.1，已验证等价） |

## 4. 手册与仓库的分工

《C++ 开发手册》覆盖语言、注释、命名、格式化与性能等通用章节；**CMake、测试、CI、git 工作流与 ECS（实体-组件-系统）
由本仓库自行定义**，入口分别是本文件、[Testing.md](Testing.md)、[EcsContract.md](EcsContract.md)
与仓库根目录的构建脚本。
