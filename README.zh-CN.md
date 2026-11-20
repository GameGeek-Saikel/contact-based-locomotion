# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL 参考演示" width="100%"/>
</p>

CBL 是面向 3D 角色的引擎无关移动内核，其**水平身体位移与接触支撑是完全物理的**：每一米水平位移都来自确定性的接触—冲量求解。动画层只提供姿态、支撑相位与接触几何，从不写水平位移。类型化协同层显式维护所有权、时序与误差账本。

参考 Demo 尚未在所有轴向上完全物理：垂直地形高度仍是宿主包含/地面跟随路径；朝向由宿主/动画写；借用的 Motion Matching 动画栈未达成五项 owner 要求（数据效率、100 角色性能、发力反馈、物理权威轨迹、地形响应）。独立评审与 PCMF 有条件批准见 [Animation system review](Docs/Architecture/AnimationSystemReview.md)；完全物理的高度与动画仍是目标。

参考 Demo 使用 Motion Matching、脚锁与显示层接地，让内核可以实际运行和验收。这些组件是为完成 Demo 而**借用**的，不是项目的技术路线；见 [Borrowed components](Docs/Reference/BorrowedComponents.md)。

## 定位

| 问题 | CBL 的回答 | 状态 |
|---|---|---|
| 身体位移从哪里来？ | 水平接触冲量经过权威、接触预算、摩擦锥、功率预算与碰撞后推动身体。根运动、输入积分与脚本位移都不写水平规范状态。 | 水平/接触已实现；垂直高度是宿主地面跟随 |
| 设计师如何构建移动技巧？ | 用接触程序设计：移动模式、转向曲线、冲量档、逐肢发力点、表面响应。求解器产生运动，平衡性显式且可测试。 | 部分实现 |
| 只支持人形吗？ | 契约提供 8 个逐肢通道；六足站姿走同一套预算、支撑、求解与协同路径。步态是数据，不在求解器里分物种。 | 内核边界已实现 |
| 1 tick 延迟怎么办？ | 目标：从上一份真实报告预测本 tick 报告，再用真实报告在同帧矫正。当前参考管线仍使用 1 tick 闩锁。 | 目标设计 |
| 动画层怎么办？ | Motion Matching 与脚锁是借用的基线，未达成五项 owner 要求；目标是紧凑的物理耦合运动场（PCMF）与接触约束求解。 | 借用基线；未批准；PCMF 原型有条件批准 |
| 为什么不用学习模型？ | 位移层没有网络、训练数据或推理；成本按 tick 固定，随接触数增长，而不是随模型或数据库增长。 | 内核已有实测 |
| 100 角色性能怎么办？ | 动画侧成本约平地 24 us/角色、课程 69-82 us/角色；100 角色 2.4-8.2 ms，超过 1.5 ms 动画目标。内核成本另计。 | 未达成；PCMF 条件目标 |

完整口径见 [Positioning](Docs/Architecture/Positioning.md)。简版：CBL 只主张位移内核、协同契约、形态中立通道模型，以及这套核心的性能与验证；不主张 Motion Matching、inertialization、脚部 IK、脚锁、地面重基、胶囊移动或动画资产。

## 已实现

- 确定性内核：48 字节量化规范状态、60 Hz 固定 tick、权威仲裁、接触预算、摩擦锥、能量投影、支撑约束、collide-and-slide、回放哈希与稳定 C ABI。
- 协同契约：固定容量 `MotionQuery`、`MotionReport`、`MotionLedger`；1 tick 闩锁；权威模式；残差账本。
- 形态中立协同：8 个逐肢通道；六足切片走同一套预算、求解与闩锁。
- 参考 Demo 三种模式：融合（默认）、动画、物理。融合模式中内核是水平身体位置的唯一写者；垂直高度是宿主地面跟随路径。
- C++20、CMake 3.24+、OpenGL 3.3，并为 C#、GDScript、Rust 与引擎插件提供 C ABI。

已知限制：Demo 的逐腿发力衰减、调速器与专用滑移探针已按绝对接触点—锚点距离口径工作（含一 tick 2 cm 与缓慢 5 cm 两类情形）；显示层接地释放与相机转向/起步/转身等动作质量探针仍使用鞋底速度诊断。详见 [Foot slip metric](Docs/Architecture/SlipMetric.md)。借用的动画栈未达成五项 owner 要求；动画侧成本约平地 24 us/角色、课程 69-82 us/角色，100 角色 2.4-8.2 ms，超过 1.5 ms 动画目标。垂直地形高度是宿主地面跟随路径。详见 [Animation system review](Docs/Architecture/AnimationSystemReview.md)。

## 借用栈

| 组件 | 在 Demo 中的角色 | 是否主张 |
|---|---|---|
| Motion Matching 运行时 | 姿态选择、搜索、过渡 | 否 |
| Inertialization | 过渡连续性 | 否 |
| 胶囊控制器原语 | 扫掠、坡度、台阶、贴地 | 否 |
| 脚锁、脚部 IK、地面重基 | 让显示姿态贴住表面 | 否 |
| Universal Animation Library 资产 | 角色与动画片段 | 否 |

内核可以换接其它动画栈。如果替换动画层会让内核测试失败，说明边界划错了。

## 架构

| 层 | 职责 | 代码 | 状态 |
|---|---|---|---|
| 物理内核 | 规范状态、权威、接触预算、摩擦、冲量、能量、collide-and-slide | `Cbl/` | CBL 贡献 |
| 动画 | Motion Matching 或其它姿态源、脚锁、接地 | `Animation/`；Demo 适配在 `Demo/Animation` | 借用基线；未达成五项要求 |
| 协同与桥 | `MotionQuery` / `MotionReport` / `MotionLedger`、固定 tick、闩锁或预测、残差账本 | `Cbl/Core/Coupling` 与 `Bridge/` | CBL 贡献 |

设计从 [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) 开始；口径与目标设计见 [Positioning](Docs/Architecture/Positioning.md)、[Latency](Docs/Architecture/Latency.md)、[Motion adaptation](Docs/Architecture/MotionAdaptation.md)。规范长文见 [Docs/Paper/](Docs/Paper/README.md) 的中英 LaTeX 论文。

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
| `Animation/` | 引擎无关动画运行时（借用基线） |
| `Bridge/` | `MotionReport` 到 `AnimGaitState` 的协同桥 |
| `Demo/` | 参考宿主：共享工具、动画适配器与三种 Demo 模式 |
| `Test/` | 内核、验收、宿主与框架测试 |
| `Benchmarks/` | 内核与动画微基准 |
| `Docs/` | 架构、实现、测试、调研、参考、动画制作与论文 |
| `Build/` | CMake 模块、批处理脚本与生成物 |

## 测试

```cmd
Build\cbl.bat -Task test       rem 64 个 CTest 项，612 个 GoogleTest 用例
Build\cbl.bat -Task gate       rem clang-cl 严格告警
Build\cbl.bat -Task format     rem clang-format 23.1.2 基线
Build\cbl.bat -Task lint       rem 源码模式扫描
```

CTest 每个测试目标注册一项。64 项覆盖内核、验收、动画、物理、Demo 探针与基准；六个 GoogleTest 二进制共 612 个用例。目标清单、探针矩阵与验收证据见 [Docs/Testing/README.md](Docs/Testing/README.md)。

## 文档

| 主题 | 文档 |
|---|---|
| 文档索引 | [Docs/README.md](Docs/README.md) |
| 定位与主张边界 | [Docs/Architecture/Positioning.md](Docs/Architecture/Positioning.md) |
| 架构总览 | [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) |
| 延迟目标 | [Docs/Architecture/Latency.md](Docs/Architecture/Latency.md) |
| 动画适配目标 | [Docs/Architecture/MotionAdaptation.md](Docs/Architecture/MotionAdaptation.md) |
| 动画系统评审 | [Docs/Architecture/AnimationSystemReview.md](Docs/Architecture/AnimationSystemReview.md) |
| 脚部滑移口径 | [Docs/Architecture/SlipMetric.md](Docs/Architecture/SlipMetric.md) |
| 借用组件 | [Docs/Reference/BorrowedComponents.md](Docs/Reference/BorrowedComponents.md) |
| 架构论文 | [Docs/Paper/README.md](Docs/Paper/README.md) |
| 动画运行时 | [Docs/Architecture/Animation.md](Docs/Architecture/Animation.md) |
| 协同层 | [Docs/Architecture/Coupling.md](Docs/Architecture/Coupling.md) |
| 帧管线 | [Docs/Architecture/FramePipeline.md](Docs/Architecture/FramePipeline.md) |
| 宿主接入 | [Docs/Reference/HostIntegration.md](Docs/Reference/HostIntegration.md) |
| C ABI | [Docs/Reference/CAbi.md](Docs/Reference/CAbi.md) |
| 测试 | [Docs/Testing/README.md](Docs/Testing/README.md) |
| 调研 | [Docs/Research/README.md](Docs/Research/README.md) |

## 许可证

[MIT](LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
