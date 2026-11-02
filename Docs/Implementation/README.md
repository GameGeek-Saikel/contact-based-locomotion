# 实现

构建、测试与接入文档。

## 构建

~~~cmd
pwsh -NoProfile -File Build/cbl.ps1 -Task all          # 配置 + 构建 + 测试（MSVC 门禁）
pwsh -NoProfile -File Build/cbl.ps1 -Task gate         # clang-cl 严格告警门禁
pwsh -NoProfile -File Build/cbl.ps1 -Task format -Fix  # 就地格式化
pwsh -NoProfile -File Build/cbl.ps1 -Task lint         # 源码模式扫描
pwsh -NoProfile -File Build/cbl.ps1 -Task run               # 构建并启动集成 Demo
pwsh -NoProfile -File Build/cbl.ps1 -Task run -Mode physics --scenario walk
pwsh -NoProfile -File Build/cbl.ps1 -Task run -Mode animation
~~~

`cbl.ps1` 只是任务分发：真正的构建逻辑仍在 `build.ps1` / `build-clang.ps1` 里，
旧命令继续可用。四道门禁共用的工具链解析、git 非交互与网络预检在
`Build/lib/CblToolchain.ps1`，避免"改一处、另一处漂移"。

CMake 预设（预置文件在 `Build/`，因此必须在 `Build/` 下执行）：

~~~bash
cd Build
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
~~~

首次配置需要网络。GitHub HTTPS 受限时使用 `-SshGit`。

## CMake 选项

| 选项 | 默认 | 作用 |
|---|---|---|
| `CBL_WARNINGS_AS_ERRORS` | ON | 编译警告作为错误 |
| `CBL_DISABLE_EXCEPTIONS` | ON | 内核关闭 C++ 异常 |
| `CBL_BUILD_TESTS` | ON | 构建测试 |
| `CBL_BUILD_DEMO` | ON | 构建 3D 测试场景 |
| `CBL_BUILD_KERNEL` | ON | 构建 `CBLKernel` |
| `CBL_BUILD_ANIMATION` | ON | 构建引擎无关动画运行时 `CBLAnimation` |
| `CBL_BUILD_PHYSICS_LAB` | ON | 构建纯物理 headless Lab（要求 Kernel） |
| `CBL_BUILD_PHYSICS_LAB_VISUAL` | ON | 构建纯物理可视化宿主；要求 Demo 与 `CBL_BUILD_PHYSICS_LAB`，缺依赖时配置直接失败 |
| `CBL_BUILD_ANIMATION_LAB_VISUAL` | ON | 构建经典 Motion Matching Lab（要求 Demo） |
| `CBL_BUILD_BENCH` | OFF | 构建微基准 |
| `CBL_CHECK_HEADER_SELF_CONTAINMENT` | ON（预设） | 公共头独立编译 |
| `CBL_INSTALL` | ON | 导出 CMake 包 |
| `CBL_DISABLE_RTTI` | ON | 内核关闭 RTTI |
| `CBL_STRICT_FP` | ON | 固定浮点纪律 |

## 文档

- [Animation runtime](AnimationRuntime.md)
- [Demo](Demo.md)
- [Demo architecture](DemoArchitecture.md)
- [Physics Lab](../Testing/PhysicsLab.md)
- [Animation Lab](../Testing/AnimationLab.md)
- [测试](../Testing.md)
- [构建门禁](../BuildGates.md)
- [宿主接入](../HostIntegration.md)
- [C ABI](../CAbi.md)
- [ECS 契约](../EcsContract.md)
- [LDF](../LdfSchema.md)
- [依赖](../Dependencies.md)
- [数值模型](../NumericModel.md)
- [性能预算](../PerformanceBudget.md)
