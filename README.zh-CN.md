# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/showcase-fused.png" alt="CBL 参考演示" width="100%"/>
</p>

CBL 是面向 3D 角色的引擎无关移动架构，包含两项贡献：拥有水平/接触身体状态的确定性接触冲量内核，以及用于动画的物理耦合运动场（PCMF）。垂直高度、朝向与碰撞是记账运动学通道，各有显式预算。PCMF 写入姿态、相位/接触计划提案、锚点与报告，从不写身体状态。类型化耦合层显式维护所有权、tick 顺序、预测与误差账本。

参考 Demo 使用 Motion Matching、脚锁与显示层接地，让内核可以实际运行和验收。这些组件是为完成 Demo 而**借用**的，不是目标动画架构；见 [Borrowed components](Docs/Reference/BorrowedComponents.md)。

## 定位

| 问题 | CBL 的回答 | 状态 |
|---|---|---|
| 身体位移从哪里来？ | 水平/接触运动来自接触冲量（在授权、接触预算、摩擦锥、功率预算与碰撞约束之后）。内核也拥有记账的高度/朝向/碰撞通道；根运动、输入积分与脚本位移都不写身体状态。 | 内核核心已实现；高度/朝向/碰撞记账 |
| 设计师如何构建移动技巧？ | 用接触程序设计：移动模式、转向曲线、冲量档、逐肢力作用点、表面响应。内核产生运动，平衡性显式且可测试。 | 目标设计；内核数据路径已存在 |
| 只支持人形吗？ | 契约提供 8 个逐肢通道；六足站姿走同一套预算、支撑、求解与耦合路径。步态是数据，不在求解器里分物种。 | 内核边界已实现；PCMF 原型为人形 |
| 一个 tick 的延迟怎么办？ | 耦合层从上一份真实报告预测当前 tick 报告并交给内核，姿态求值后再用真实报告校正。 | 运动调度原型已实现；完整延迟矩阵仍待指定验收 |
| 动画层怎么办？ | 紧凑的物理耦合运动场（PCMF）：连续相位参数化运动基元、单一接触约束求解与逐肢力反馈。 | 原型已实现；完整验收门槛待达成 |
| 为什么不用学习模型？ | 位移层没有网络、训练数据或推理；成本按 tick 固定，随接触数增长，而不是随模型增长。 | 内核已有实测 |
| 性能怎么办？ | PCMF 性能与规模化是未来工作；目前不强制角色数量或帧时间要求，也不主张 PCMF 基准。 | 未来工作；未实测 |

完整主张边界见 [Positioning](Docs/Architecture/Positioning.md)。CBL 主张位移内核、耦合契约、形态中立通道模型与 PCMF 设计；不主张 Motion Matching、inertialization、脚部 IK、脚锁、地面重基、胶囊移动或动画资产。

## 已实现

- 确定性内核：48 字节量化规范状态、60 Hz 固定 tick、授权仲裁、接触预算、摩擦锥、能量投影、支撑约束、collide-and-slide、回放哈希与稳定 C ABI。
- 运动契约：固定容量的查询/报告/计划/姿态块，承载相位、模式、支撑、接触坐标系、逐肢力/冲量、锚点、显示残差与预测债务。
- 耦合层：参考路径的一 tick 闩锁，以及带计划槽、预测、校正、刷新/变更、租约、债务与接触空洞账本的调度器。
- PCMF 动画层：程序化紧凑场、离散接触模式、相位提案、接触计划草稿、双骨接触求解与逐肢力响应。
- 形态中立耦合：8 个逐肢通道；六足切片走同一套预算、求解与耦合路径。
- 三个展示层：融合内核 + PCMF 的 Demo 本体（真实 UAL 模型/动画）、真实 UAL 片段物理展示、PCMF 纯动画展示；借用参考模式仍保留。
- C++20、CMake 3.24+、OpenGL 3.3，并为 C#、GDScript、Rust 与引擎插件提供 C ABI。

已知限制：PCMF 是有界的人形原型，不是实测生产结果；二进制场资产、覆盖优化、质量-片段门槛、完整地形矩阵与性能/规模化目标仍属待指定工作。高度/朝向/碰撞是记账通道，不是接触冲量物理。内核定点逐位确定；PCMF 原型在同一输入序列下确定，完整决策记录回放仍属待指定工作。详见 [Claim boundary](Docs/Architecture/ClaimBoundary.md) 与 [Status](Docs/Architecture/Status.md)。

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
| 物理内核 | 规范状态、授权、接触预算、摩擦、冲量、能量、collide-and-slide、朝向、高度 | `Cbl/Core/`、`Cbl/Math/` | CBL 贡献；核心已实现 |
| 耦合层 | 运动契约、计划槽、固定 tick、预测、校正、租约、债务账本 | `Cbl/Coupling` | CBL 贡献；原型已实现 |
| 动画层 | 紧凑运动场、离散模式、相位提案、接触计划草稿、接触约束求解、力反馈、姿态/报告 | `Cbl/Animation/Pcmf/` | 人形原型已实现；借用 Motion Matching 后端仍在 `Demo/Reference/Animation`/`Demo/Animation` |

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
Build\run-demo.bat -Mode fused              rem Demo 本体（默认）
Build\run-demo.bat -Mode physics            rem 真实 UAL 片段物理展示
Build\run-demo.bat -Mode animation          rem PCMF 融合预设展示
Build\run-demo.bat -Mode physics -Terrain stairs   rem 启动时切换地形
Build\run-demo.bat -Mode animation --preset 1      rem Walk→Jog 融合预设
Build\run-demo.bat -Mode capsule                   rem 胶囊参考
Build\run-demo.bat -Check                   rem 层冒烟、重定向门禁与截图
Build\cbl.bat -Task run -Mode fused         rem 脚本化启动
```

| 模式 | 内容 | 文档 |
|---|---|---|
| `fused`（默认） | 内核接触/力驱动的 Demo 本体 + 完整 PCMF 场 + 计划/修正；课程地形与调试 HUD | [Demo](Docs/Implementation/Demo.md) |
| `physics` | 单条真实 UAL 动画自动播放，内核驱动；显示发力、位移、滑移、逐脚载荷，支持动画/地形 UI 切换 | [Demo](Docs/Implementation/Demo.md) |
| `animation`（`pcmf` 别名） | 参考身体 + PCMF 融合预设（Walk→Jog、方向扫掠、原地转身）与四种地形 | [PCMF 展示](Docs/Implementation/PcmfPreview.md) |
| `reference` / `reference-animation` / `capsule` | 借用的 Motion Matching 融合/纯动画参考与胶囊物理参考 | [Animation Lab](Docs/Testing/AnimationLab.md)、[Physics Lab](Docs/Testing/PhysicsLab.md) |

每次展示运行会在 `Build/out/logs` 下写入 `demo.log`、`input.log` 与 `ticks.csv`（可用 `--log-dir` 改写）；`--log-selftest` 校验会话文件。三个展示层共用 PCMF HUD；`F1` 隐藏，`Ctrl+Q` 退出。参考 AnimationLab 模式保留自己的面板（默认英文，`F3` 切中文，`F2` 收起）。见 [Debug UI](Docs/Implementation/DebugUi.md)。

## 接入

| 消费者 | 入口 |
|---|---|
| C++ 内核宿主 | `#include <Cbl/Cbl.h>` |
| 耦合宿主 | `#include <Cbl/Coupling/Contract.h>`、`#include <Cbl/Coupling/MotionScheduler.h>` |
| PCMF 后端 | `#include <Cbl/Animation/Pcmf/Pcmf.h>` |
| C ABI 宿主 | `#include <Cbl/Abi/CblAbi.h>` |
| 引擎宿主 | [Host integration](Docs/Reference/HostIntegration.md) |

## 仓库布局

| 路径 | 内容 |
|---|---|
| `Cbl/` | 引擎无关物理内核、运动契约/调度与 PCMF 原型 |
| `Cbl/Coupling/` | 运动契约、闩锁调度器、运动调度器与账本 |
| `Cbl/Animation/Pcmf/` | PCMF 原型 |
| `Demo/Reference/Animation/` | 借用的 Motion Matching/脚锁/接地参考运行时（包含前缀 `Animation/`） |
| `Demo/Reference/Bridge/` | 内核动画报告到耦合快照的桥（包含前缀 `Bridge/`） |
| `Demo/` | 参考宿主：共享工具、动画适配器、PCMF 预览与四种 Demo 模式 |
| `Test/` | 内核、验收、宿主与框架测试 |
| `Benchmarks/` | 内核与动画微基准 |
| `Docs/` | 架构、实现、测试、调研、参考、动画制作与论文 |
| `Build/` | CMake 模块、批处理脚本与生成物 |

## 测试

```cmd
Build\cbl.bat -Task test       rem 74 个 CTest 项，656 个 GoogleTest 用例
Build\cbl.bat -Task gate       rem clang-cl 严格告警
Build\cbl.bat -Task format     rem clang-format 23.1.2 基线
Build\cbl.bat -Task lint       rem 源码模式扫描
```

CTest 每个测试目标注册一项。74 项覆盖内核、验收、动画、物理、Demo 探针与基准；九个 GoogleTest 二进制共 656 个用例。目标清单、探针矩阵与验收证据见 [Docs/Testing/README.md](Docs/Testing/README.md)。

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
| Motion contract | [Docs/Architecture/Contract.md](Docs/Architecture/Contract.md) |
| 场资产 | [Docs/Architecture/FieldAsset.md](Docs/Architecture/FieldAsset.md) |
| 状态矩阵 | [Docs/Architecture/Status.md](Docs/Architecture/Status.md) |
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
