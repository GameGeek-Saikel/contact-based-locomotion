# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL 参考演示" width="100%"/>
</p>

CBL 是面向 3D 角色的引擎无关移动架构，包含两项贡献：拥有水平/接触身体状态的确定性接触冲量内核，以及用于动画的物理耦合运动场（PCMF）。垂直高度、朝向与碰撞是记账运动学通道，各有显式预算。PCMF 写入姿态、相位/接触计划提案、锚点与报告，从不写身体状态。类型化耦合层显式维护所有权、tick 顺序、预测与误差账本。

参考 Demo 使用 Motion Matching、脚锁与显示层接地，让内核可以实际运行和验收。这些组件是为完成 Demo 而**借用**的，不是目标动画架构；见 [Borrowed components](Docs/Reference/BorrowedComponents.md)。

## 定位

| 问题 | CBL 的回答 | 状态 |
|---|---|---|
| 身体位移从哪里来？ | 水平/接触运动来自接触冲量（在授权、接触预算、摩擦锥、功率预算与碰撞约束之后）。内核也拥有记账的高度/朝向/碰撞通道；根运动、输入积分与脚本位移都不写身体状态。 | 内核核心已实现；高度/朝向/碰撞记账 |
| 设计师如何构建移动技巧？ | 用接触程序设计：移动模式、转向曲线、冲量档、逐肢力作用点、表面响应。内核产生运动，平衡性显式且可测试。 | 目标设计；内核数据路径已存在 |
| 只支持人形吗？ | 契约提供 8 个逐肢通道；六足站姿走同一套预算、支撑、求解与耦合路径。步态是数据，不在求解器里分物种。 | 内核边界已实现；PCMF 目标 |
| 一个 tick 的延迟怎么办？ | 目标：从上一份真实报告预测当前 tick 报告并交给内核，姿态求值后再用真实报告校正。 | 目标设计 |
| 动画层怎么办？ | 目标是紧凑的物理耦合运动场（PCMF）：连续相位参数化运动基元、单一接触约束求解与逐肢力反馈。 | 设计已指定；以原型验收门槛为准 |
| 为什么不用学习模型？ | 位移层没有网络、训练数据或推理；成本按 tick 固定，随接触数增长，而不是随模型增长。 | 内核已有实测 |
| 性能怎么办？ | PCMF 性能与规模化是未来工作；目前不强制角色数量或帧时间要求，也不主张 PCMF 基准。 | 未来工作；未实测 |

完整主张边界见 [Positioning](Docs/Architecture/Positioning.md)。CBL 主张位移内核、耦合契约、形态中立通道模型与 PCMF 设计；不主张 Motion Matching、inertialization、脚部 IK、脚锁、地面重基、胶囊移动或动画资产。

## 已实现

- 确定性内核：48 字节量化规范状态、60 Hz 固定 tick、授权仲裁、接触预算、摩擦锥、能量投影、支撑约束、collide-and-slide、回放哈希与稳定 C ABI。
- 耦合契约：固定容量 `MotionQuery`、`MotionReport`、`MotionLedger`；授权模式；残差账本。目标 v2 扩展承载朝向/高度、逐肢力/冲量与预测字段。
- 形态中立耦合：8 个逐肢通道；六足切片走同一套预算、求解与耦合路径。
- 参考 Demo 三种模式：融合（默认）、动画、物理。
- C++20、CMake 3.24+、OpenGL 3.3，并为 C#、GDScript、Rust 与引擎插件提供 C ABI。

已知限制：PCMF 是已指定目标，不是实测结果。性能与规模化是未来工作；目前不强制角色数量或帧时间要求。高度/朝向/碰撞是记账通道，不是接触冲量物理。内核定点逐位确定；闭环 PCMF 按决策记录回放确定。详见 [Claim boundary](Docs/Architecture/ClaimBoundary.md) 与 [Status](Docs/Architecture/Status.md)。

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
| 物理内核 | 规范状态、授权、接触预算、摩擦、冲量、能量、collide-and-slide、朝向、高度 | `Cbl/` | CBL 贡献；核心已实现，v2 契约目标 |
| PCMF | 紧凑运动场、接触约束求解、力反馈、姿态/报告 | `Animation/PCMF/` 目标；参考后端在 `Animation/`/`Demo/Animation` | 目标架构 |
| 耦合与桥 | `MotionQueryV2` / `MotionReportV2` / `MotionLedger`、固定 tick、预测、校正、账本 | `Cbl/Core/Coupling` 与 `Bridge/` | 契约已实现；v2 目标 |

设计从 [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) 开始；主张边界、PCMF 与验收门槛见 [Positioning](Docs/Architecture/Positioning.md)、[Latency](Docs/Architecture/Latency.md)、[Motion adaptation](Docs/Architecture/MotionAdaptation.md)、[PCMF 验收门槛](Docs/Architecture/AnimationSystemReview.md)。规范性长文见 [Docs/Paper/](Docs/Paper/README.md) 的中英 LaTeX 论文。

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

调试面板默认打开，启动语言为英文；`F3` 或 `--debug-language zh` 切换到中文。`F1` 隐藏面板，`F2` 收起面板，`Ctrl+Q` 退出。见 [Debug UI](Docs/Implementation/DebugUi.md)。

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
| `Bridge/` | `MotionReport` 到 `AnimGaitState` 的耦合桥 |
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
| 文档索引与编写规范 | [Docs/README.md](Docs/README.md) |
| 定位与主张边界 | [Docs/Architecture/Positioning.md](Docs/Architecture/Positioning.md) |
| 架构总览 | [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) |
| 延迟目标 | [Docs/Architecture/Latency.md](Docs/Architecture/Latency.md) |
| 主张边界 | [Docs/Architecture/ClaimBoundary.md](Docs/Architecture/ClaimBoundary.md) |
| 相位模型 | [Docs/Architecture/PhaseModel.md](Docs/Architecture/PhaseModel.md) |
| 接触计划 | [Docs/Architecture/ContactPlan.md](Docs/Architecture/ContactPlan.md) |
| Contract v2 | [Docs/Architecture/ContractV2.md](Docs/Architecture/ContractV2.md) |
| 场资产 | [Docs/Architecture/FieldAsset.md](Docs/Architecture/FieldAsset.md) |
| 状态矩阵 | [Docs/Architecture/Status.md](Docs/Architecture/Status.md) |
| 架构改进清单 | [Docs/Architecture/ImprovementBacklog.md](Docs/Architecture/ImprovementBacklog.md) |
| PCMF 规范 | [Docs/Architecture/MotionAdaptation.md](Docs/Architecture/MotionAdaptation.md) |
| PCMF 验收门槛 | [Docs/Architecture/AnimationSystemReview.md](Docs/Architecture/AnimationSystemReview.md) |
| 脚部滑移度量 | [Docs/Architecture/SlipMetric.md](Docs/Architecture/SlipMetric.md) |
| 借用组件 | [Docs/Reference/BorrowedComponents.md](Docs/Reference/BorrowedComponents.md) |
| 架构论文 | [Docs/Paper/README.md](Docs/Paper/README.md) |
| 动画运行时 | [Docs/Architecture/Animation.md](Docs/Architecture/Animation.md) |
| 耦合层 | [Docs/Architecture/Coupling.md](Docs/Architecture/Coupling.md) |
| 帧流水线 | [Docs/Architecture/FramePipeline.md](Docs/Architecture/FramePipeline.md) |
| 宿主接入 | [Docs/Reference/HostIntegration.md](Docs/Reference/HostIntegration.md) |
| C ABI | [Docs/Reference/CAbi.md](Docs/Reference/CAbi.md) |
| 测试 | [Docs/Testing/README.md](Docs/Testing/README.md) |
| 研究 | [Docs/Research/README.md](Docs/Research/README.md) |

## 许可证

[MIT](LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
