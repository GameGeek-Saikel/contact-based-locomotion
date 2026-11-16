# 文档

CBL 文档按模块组织。第一次阅读从[架构总览](Architecture/Overview.md)开始；运行示例见[Demo](Implementation/Demo.md)。

## 架构

| 文档 | 内容 |
|---|---|
| [Overview](Architecture/Overview.md) | 三层职责、融合 Demo、所有权、tick 数据流 |
| [Kernel](Architecture/Kernel.md) | 内核职责、保证、Coupling 接口 |
| [Animation](Architecture/Animation.md) | Motion Matching、LMM、脚锁、地面重基 |
| [Coupling](Architecture/Coupling.md) | 契约、时间线、权限、根运动账本 |
| [Frame pipeline](Architecture/FramePipeline.md) | tick 顺序、频率、回退、回放 |

## 内核规范

| 文档 | 内容 |
|---|---|
| [CBL 内核规范](../CBL架构实现规范.md) | 流水线、状态、冲量、接触、权威、时间、验收 |
| [Kernel modules](KernelArchitecture.md) | 模块、依赖、系统表 |
| [Numeric model](NumericModel.md) | 量子、表示、误差、更新率 |
| [LDF](LdfSchema.md) | 移动模式、转向、冲量档、介质 |

## 实现

| 文档 | 内容 |
|---|---|
| [Implementation](Implementation/README.md) | 构建、测试、接入 |
| [Animation runtime](Implementation/AnimationRuntime.md) | Animation/ 运行时、数据库、搜索、脚锁、重基与 Demo 接入 |
| [Demo](Implementation/Demo.md) | 运行、控制、参数、调试图层 |
| [Demo architecture](Implementation/DemoArchitecture.md) | 一个 Demo、融合档与两个子集、位移层与单帧顺序 |
| [Debug UI](Implementation/DebugUi.md) | 四页 ImGui 调参面板、快捷键、逐片段逐腿发力覆盖、性能与物理读数 |
| [Physics Lab](Testing/PhysicsLab.md) | 纯物理 headless 命令、哈希和测试 |
| [Animation Lab](Testing/AnimationLab.md) | UAL1+UAL2 经典 Motion Matching、WASD/C&S、轨道相机 |
| [Testing](Testing.md) | 测试命令、目标、验收 |
| [Build gates](BuildGates.md) | 编译、格式、源码模式、消毒器 |
| [Host integration](HostIntegration.md) | 宿主交付物与接入步骤 |
| [C ABI](CAbi.md) | C 二进制接口 |
| [ECS contract](EcsContract.md) | 组件与系统契约 |
| [Dependencies](Dependencies.md) | 第三方白名单与复用规则 |
| [Performance](PerformanceBudget.md) | 性能指标与预算 |

## 调研

| 文档 | 内容 |
|---|---|
| [Motion Matching 与 LMM](Research/motion-matching.md) | 算法、工业实现、LMM |
| [动画工程](Research/animation-engineering.md) | 代码/数据位移、脚锁、inertialization |
| [斜坡接地](Research/grounding-and-slopes.md) | 工业原语与先埋后抬 |
| [内核数学审计](Research/kernel-math-audit.md) | 量化、积分、能量、接触载荷、验证矩阵 |
| [数学验证报告](Research/math-verification.md) | 命题账本、Stage A 均衡求解、修复项、非声明与残余风险 |
| [动画场景与已知问题](Research/animation-industry-bugs.md) | 台阶、侧移、预测、过渡、碰撞与公开 bug |
| [接触冲量驱动原型](Research/contact-impulse-drive.md) | 预处理接触目标、锚点滑移验收与回退原因 |

## 计划

| 文档 | 内容 |
|---|---|
| [Roadmap](Roadmap.md) | Stage A–E 与实现顺序 |
| [Glossary](Glossary.md) | 术语 |
