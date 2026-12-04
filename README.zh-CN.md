# 基于接触的运动系统（CBL）

<p align="center">
  <img src="Docs/Assets/readme/demo-pure-physics.png" alt="纯物理：CBL 内核在平地上驱动单个创作片段" width="100%"/>
</p>

CBL 是一个与引擎无关的移动架构。移动设计师按动画、肢体、接触段填写一条带符号的接触行：摩擦需求、起始延迟、
以牛顿秒计的正向冲量，以及投送窗口上的带符号曲线。确定性内核解析接触载荷、摩擦锥、功率预算、重力与碰撞，
把已投送冲量积分成水平身体位移。动画只提供姿态；它从不写身体状态，也不创作力。

身体速度是已投送净冲量的积分，不是控制器伺服的目标。

## 当前可用

| 界面 | 状态 | 范围 |
|---|---|---|
| [CBL 参数工作台](Tools/README.md) | 已实现 | 导入 UAL 片段，分析接触窗口、足底轨迹与根运动，编写接触行，生成并检查驱动档案库，以测量参考作虚影预览 CBL 回放。 |
| Demo：纯物理 | 已实现 | `--mode physics` 在平地上逐个播放创作片段。位移与接触由内核负责，可见姿态由片段提供。 |
| 融合层与纯动画层 | 代码仍在 | `--mode fused` 与 `--mode animation` 仍可构建运行，但不属于本 README 描述的范围。 |

## 模型

| 问题 | CBL 的回答 |
|---|---|
| 身体位移从哪来 | 活动行经载荷、摩擦锥、功率预算、重力与碰撞后的已投送接触冲量。没有目标速度。 |
| 设计师写什么 | 按动画、肢体、接触段填写摩擦、起始延迟、冲量、曲线、制动与分割。 |
| 哪条行生效 | 被强制片段的接触计划。检测到的接触窗口开合支撑点，耦合层每 tick 提交唯一指令。 |
| 推力指向哪里 | 行在角色坐标中创作的冲量向量，按身体朝向旋转；不是输入方向。 |
| 身体怎么停 | 过渡制动：接地且无输入时施加一个介质重力，按载荷分配，受身体动量上限约束。 |
| 动画做什么 | 姿态与提议的接触计划。它读内核力，从不写力。 |

完整模型见[驱动模型](Docs/Architecture/DriveModel.md)，数值见[驱动数值](Docs/Architecture/DriveNumbers.md)。

## 截图

| 工作台 | 纯物理 |
|---|---|
| ![工作台总览](Docs/Assets/readme/studio-overview-zh.png) | ![纯物理读数](Docs/Assets/readme/demo-pure-physics-readout.png) |
| 分析、编写并预览一个片段。 | 内核力、足底载荷、位移、速度、滑移、接触与已提交指令。 |

| 接触曲线 | 调试图层 |
|---|---|
| ![接触曲线](Docs/Assets/readme/studio-curves-zh.png) | ![调试图层](Docs/Assets/readme/studio-debug-zh.png) |
| 整个片段的足底轨迹与根速度。 | 接地投影贴花、足端轨迹、滑移与创作冲量。 |

## 构建

    git lfs install
    git lfs pull
    Build\cbl.bat -Task all

Build\cbl.bat 是 Windows 上的入口。任务：configure、build、test、all、gate、format、lint、artifacts、anim、
clean、run。

手动 CMake，从仓库根开始：

    cmake --preset dev
    cmake --build --preset dev
    ctest --preset dev

## 运行纯物理

    Build\run-demo.bat -Mode physics

该层以 Walk_Fwd_Loop 在平地上启动。物理面板选择任一创作片段；每次选择都会从片段第一帧重新开始。循环片段以
接触窗口测得的地面身体速度入场，一次性片段从静止开始。面板显示内核力、足底载荷、位移、速度、滑移与已提交
指令。F1 开关 HUD，R 重置，Ctrl+Q 退出。

## 工作台

    cd Tools
    npm install
    npm run dev

工作台分析 UAL 片段、编写接触行、生成并检查驱动档案库，并预览 CBL 回放。见 [Studio](Tools/README.md)。

## 验证

- Build\cbl.bat -Task build 构建内核、耦合层、测试与演示。
- CTest 注册 80 个条目；三个融合层探针是已知失败，一个探针跳过。纯物理探针通过。见[已知失败](Docs/Testing/KnownFailures.md)。
- 工作台通过 typecheck、单元测试、生产构建、隔离检查与 CBL 预览端到端测试。见[测试](Docs/Testing/README.md)。

## 仓库结构

| 路径 | 内容 |
|---|---|
| Cbl | 内核、耦合契约与 PCMF |
| Demo | 参考演示、动画运行时与资产 |
| Tools | CBL 参数工作台 |
| Test | 单元、一致性、验收测试 |
| Benchmarks | 内核与宿主基准 |
| Docs | [文档](Docs/README.md)与论文 |
| Build | CMake 模块、批处理入口、生成物 |

## 文档

文档只描述当前架构：逐动画驱动行、指令、带符号曲线、身体级过渡制动与定点驱动路径。当前树就是参考。
从[文档](Docs/README.md)开始。

## 许可

MIT，见 [LICENSE](LICENSE)。借用资产保留各自许可，见[借用组件](Docs/Reference/BorrowedComponents.md)。
