# 构建门禁

提交前的编译、格式、源码模式与消毒器门禁。构建系统目录是 `Build/`（CMake 项目文件、预设、
CMake 模块与全部脚本都在这里，仓库根没有 `CMakeLists.txt`）。

## 命令

| 门禁 | 命令 | 口径 |
|---|---|---|
| MSVC | `pwsh -File Build/build.ps1 -Action All` | MSVC `/W4 /WX` |
| clang-cl | `pwsh -File Build/build-clang.ps1 -Action All` | clang-cl + GNU 严格集 |
| 格式 | `pwsh -File Build/format-check.ps1` | clang-format 23.1.2 |
| 源码模式 | `pwsh -File Build/lint-source-patterns.ps1` | `[[nodiscard]] void`、死常量 |
| 消毒器 | CI `sanitizers` 作业 | ASan + UBSan |

## clang 门禁

脚本 `Build/build-clang.ps1` 使用 LLVM 23.1.2；路径由 `-ClangRoot` 或 `CBL_CLANG_ROOT` 指定。配置固定：

~~~text
-DCBL_BUILD_DEMO=ON -DCBL_BUILD_TESTS=ON -DCBL_BUILD_BENCH=ON
~~~

GNU 严格集：

~~~text
-Wall -Wextra -Wpedantic -Wunused-const-variable -Wignored-attributes -Wattributes
-Wtautological-compare -Wtype-limits
~~~

Demo 参与编译；运行时覆盖由 MSVC 门禁与 CI Windows 作业完成。

## 格式门禁

权威配置：仓库根 `.clang-format`。版本基线：clang-format 23.1.2；CI 使用 23.1.1，两者对当前受检文件输出一致。

受检文件集由 `Build/format-check.ps1`、`Build/lint-source-patterns.ps1` 与 `.github/workflows/ci.yml` 的 format 作业共同定义。目录清单与扩展名清单在三处保持一致。

## 消毒器

CI `sanitizers` 作业：

~~~text
-fsanitize=address,undefined -fno-omit-frame-pointer -g
-DCMAKE_BUILD_TYPE=Debug -DCBL_BUILD_DEMO=OFF -DCBL_BUILD_TESTS=ON
~~~

定点放大使用乘法；负值左移路径保持关闭。

## 版本与路径注意项

| 现象 | 处理 |
|---|---|
| clang-cl `-Wall` 等价 `/Wall` | 使用 `-Xclang -Wall` |
| `-Werror` 进入全局 flags 导致特性探针误判 | 由 `/WX` / `CBL_WARNINGS_AS_ERRORS` 逐目标提供 |
| C 编译单元使用 C++ 开关触发 D9002 | C 烟雾测试使用独立目标与 C 侧开关 |
| 本机 `ctest` 路径配置 | 使用 CMake 发行版 `ctest`，或在 `Build/` 下 `ctest --preset dev` |
| clang-format 版本漂移 | 固定 23.1.2；CI 23.1.1 与本地输出一致 |
