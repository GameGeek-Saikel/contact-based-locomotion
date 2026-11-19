# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL 参考演示" width="100%"/>
</p>

CBL 是面向 3D 游戏的引擎无关移动系统，由确定性接触/冲量内核、Motion Matching 动画运行时与类型化协同层组成。内核负责身体位移；动画运行时负责姿态选择、脚部接触与地面适配；协同层定义两者的所有权、时序与误差账本。

系统在斜坡、台阶与凹凸地形上提供响应灵敏的移动，同时保持可回放、可测试。摆动脚永不推进身体；支撑脚只有在动画标记支撑且内核确认接触后才贡献力。

## 特性

- 确定性内核：48 字节量化规范状态、60 Hz 固定 tick、权威仲裁、接触预算、摩擦锥、能量投影、回放哈希与稳定 C ABI。
- Motion Matching 运行时：57 维特征（39 基础 + 18 环境）、两级 AABB 搜索、inertialization 过渡、两骨脚锁与先埋后抬的地面重基。
- 协同契约：固定容量 `MotionQuery`、`MotionReport`、`MotionLedger`，1 tick 闩锁、权限模式与残差账本。
- 参考 Demo 三种模式：融合（默认）、动画、物理。融合模式中内核是身体位置的唯一写者。
- C++20、CMake 3.24+、OpenGL 3.3，并为 C#、GDScript、Rust 与引擎插件提供 C ABI。

## 架构

| 层 | 职责 | 代码 |
|---|---|---|
| 内核 | 规范状态、权威、接触预算、摩擦、冲量、collide-and-slide | `Cbl/` |
| 动画运行时 | Motion Matching、inertialization、根运动、脚锁、地面重基 | `Animation/`；Demo 适配在 `Demo/Animation` |
| 协同 | `MotionQuery` / `MotionReport` / `MotionLedger`、固定 tick、1 tick 闩锁 | `Cbl/Core/Coupling` 与 `Bridge/` |
| 融合 Demo | 接地门控位移、地形摩擦、逐脚探针、滑移门禁 | `Demo/App/AnimationLab/Lab/LabKernel.*` |

完整设计从 [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) 开始；内核规范见 [Docs/Paper/](Docs/Paper/README.md) 的 LaTeX 论文。

## 要求

| 项 | 版本 |
|---|---|
| CMake | 3.24 或更新 |
| C++ | C++20；Windows 上验证 MSVC 19.51+ |
| Ninja | 可选；预置使用 |
| GPU | OpenGL 3.3 core |
| Git LFS | 拉取 `Demo/Assets` 下的 GLB |
| 网络 | 仅首次配置需要，用于拉取 SDL3、glm、cgltf、stb、Dear ImGui、glad、GoogleTest、CNL 与 xxHash |

## 构建

```cmd
git lfs install
git lfs pull
Build\cbl.bat -Task all
```

`Build\cbl.bat` 是 Windows 统一入口。任务：`configure`、`build`、`test`、`all`、`gate`、`format`、`lint`、`artifacts`、`anim`、`clean`、`run`。`Build/` 下均为原生批处理，不依赖 PowerShell。

手动 CMake（仓库根）：

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

## 运行 Demo

```cmd
Build\run-demo.bat                          rem 菜单
Build\run-demo.bat -Mode animation          rem 动画子集
Build\run-demo.bat -Mode physics            rem 物理子集
Build\run-demo.bat -Check                   rem 探针与截图
Build\cbl.bat -Task run -Mode animation     rem 脚本化启动
```

| 模式 | 内容 | 文档 |
|---|---|---|
| 融合（默认） | 动画 Lab + Motion Matching + CBL 内核：接地门控、材质摩擦、脚滑门禁 | [Demo](Docs/Implementation/Demo.md)、[Demo 架构](Docs/Implementation/DemoArchitecture.md) |
| `animation` | 动画子集：UAL1/UAL2 Motion Matching、脚锁、地面重基、输入驱动移动 | [Animation Lab](Docs/Testing/AnimationLab.md) |
| `physics` | 物理子集：胶囊代理与接触求解；`--headless` 输出状态哈希 | [Physics Lab](Docs/Testing/PhysicsLab.md) |

调试图层默认打开，启动语言为英文；`F3` 或 `--debug-language zh` 切换到中文。`F1` 隐藏面板，`F2` 收起面板，`Ctrl+Q` 退出。见 [Debug UI](Docs/Implementation/DebugUi.md)。

## 接入

| 消费者 | 入口 |
|---|---|
| C++ 宿主 | `#include <Cbl/Cbl.h>` |
| C ABI 宿主 | `#include <Cbl/Abi/CblAbi.h>` |
| 引擎宿主 | [Host integration](Docs/Reference/HostIntegration.md) |

## 仓库布局

| 路径 | 内容 |
|---|---|
| `Cbl/` | 引擎无关内核库；安装目标 |
| `Animation/` | 引擎无关动画运行时 |
| `Bridge/` | `MotionReport` 到 `AnimGaitState` 的协同桥 |
| `Demo/` | 参考宿主：共享工具、动画适配器与三种 Demo 模式 |
| `Test/` | 内核、验收、宿主与框架测试 |
| `Benchmarks/` | 内核与动画微基准 |
| `Docs/` | 架构、实现、测试、调研、参考、动画制作与论文 |
| `Build/` | CMake 模块、批处理脚本与生成物 |

## 测试

```cmd
Build\cbl.bat -Task test       rem 64 个 CTest 项，602 个 GoogleTest 用例
Build\cbl.bat -Task gate       rem clang-cl 严格告警
Build\cbl.bat -Task format     rem clang-format 23.1.2 基线
Build\cbl.bat -Task lint       rem 源码模式扫描
```

CTest 每个测试目标注册一项。64 项覆盖内核、验收、动画、物理、Demo 探针与基准；六个 GoogleTest 二进制共 602 个用例。目标清单、探针矩阵与验收证据见 [Docs/Testing/README.md](Docs/Testing/README.md)。

## 文档

| 主题 | 文档 |
|---|---|
| 文档索引 | [Docs/README.md](Docs/README.md) |
| 架构总览 | [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) |
| 内核模型 | [Docs/Paper/README.md](Docs/Paper/README.md) |
| 动画运行时 | [Docs/Architecture/Animation.md](Docs/Architecture/Animation.md) |
| 协同层 | [Docs/Architecture/Coupling.md](Docs/Architecture/Coupling.md) |
| 帧管线 | [Docs/Architecture/FramePipeline.md](Docs/Architecture/FramePipeline.md) |
| 宿主接入 | [Docs/Reference/HostIntegration.md](Docs/Reference/HostIntegration.md) |
| C ABI | [Docs/Reference/CAbi.md](Docs/Reference/CAbi.md) |
| 测试 | [Docs/Testing/README.md](Docs/Testing/README.md) |
| 调研 | [Docs/Research/README.md](Docs/Research/README.md) |

## 许可证

[MIT](LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
