# 基于接触的运动系统（CBL）

<p align="center">
  <img src="Docs/Assets/readme/demo-home-2560.png" alt="斜坡上的纯物理，2560 x 1440" width="100%"/>
</p>

CBL 是一个与引擎无关的移动架构。移动设计师按动画、肢体、接触段填写一条带符号的接触行：摩擦需求、起始延迟、
以牛顿秒计的正向冲量，以及投送窗口上的带符号曲线。确定性内核解析接触载荷、摩擦锥、逐肢体支撑功率上限、重力与碰撞，
把已投送冲量积分成水平身体位移。动画只提供姿态；它从不写身体状态，也不创作力。

身体速度是已投送净冲量的积分，不是控制器伺服的目标。

## 当前可用

| 界面 | 状态 | 范围 |
|---|---|---|
| [CBL 参数工作台](Tools/README.md) | 已实现 | 导入 UAL 片段，分析接触窗口、足底轨迹与根运动，编写接触行，生成并检查驱动档案库，以测量参考作虚影预览 CBL 回放。 |
| Demo：纯物理 | 已实现 | `--mode physics` 在平地、斜面与台阶上逐个播放创作片段。位移与接触由内核负责；宿主探测鞋底、锁定支撑脚、按坡面倾斜脚掌，并给出真实法向载荷。逐肢体 `max_force`、`force_rise` 与 `peak_power` 驱动自动重力支撑，无需为每个坡度单独写 row。 |
| Demo：纯动画 | 已实现 | `--mode animation` 用纯动画层运行同一组创作片段。足部种植、脚尖/脚跟接触、坡面倾斜与下坡限速已经能保持斜面与台阶，斜面场景已可公开说明。 |
| 融合层 | 代码仍在 | `--mode fused` 仍可构建运行，但仍有 3 个融合探针已知失败，不属于本 README 描述的公开范围。 |

## 模型

| 问题 | CBL 的回答 |
|---|---|
| 身体位移从哪来 | 活动行经载荷、摩擦锥、逐肢体支撑功率上限、重力与碰撞后的已投送接触冲量。没有目标速度。 |
| 设计师写什么 | 按动画、肢体、接触段填写摩擦、起始延迟、冲量、曲线、制动与分割。 |
| 哪条行生效 | 被强制片段的接触计划。检测到的接触窗口开合支撑点，耦合层每 tick 提交唯一指令。 |
| 推力指向哪里 | 行在角色坐标中创作的冲量向量，按身体朝向旋转；不是输入方向。 |
| 身体怎么停 | 过渡制动：接地且无输入时施加一个介质重力，按载荷分配，受身体动量上限约束。 |
| 动画做什么 | 姿态与提议的接触计划。它读内核力，从不写力。 |

完整模型见[驱动模型](Docs/Architecture/DriveModel.md)，数值见[驱动数值](Docs/Architecture/DriveNumbers.md)。

## 截图

首页横幅为 2560 x 1440。下方四张截图使用 1280 x 720 文件并以 640 x 360 显示；两张 Demo 图保留完整 Showcase 调试 UI。

| 平地 | 斜坡 |
|---|---|
| <img src="Docs/Assets/readme/demo-pure-physics-flat.png" width="640" height="360" alt="平地调试 UI"> | <img src="Docs/Assets/readme/demo-pure-physics-slope-debug.png" width="640" height="360" alt="斜坡调试 UI"> |
| HUD、Showcase、骨架、接触探针、内核力、载荷、速度与滑移。 | 同一套调试 UI 在 18.26° 斜坡上，含足部种植与坡面倾斜。 |

| Studio 分析 | Studio 曲线 |
|---|---|
| <img src="Docs/Assets/readme/studio-analysis-zh-1280.png" width="640" height="360" alt="带调试叠加的中文 Studio 分析"> | <img src="Docs/Assets/readme/studio-curves-zh-1280.png" width="640" height="360" alt="中文 Studio 分析曲线"> |
| 逐肢体 Character 分组、接地投影贴花、足底滑移、发力冲量、身体速度、预览与时间轴。 | 脚高度曲线，以及同样的四项调试层、逐肢体 Character 分组与时间轴。 |

## 构建

    git lfs install
    git lfs pull
    Build\cbl.bat -Task all

Build\cbl.bat 是 Windows 上的入口。任务：configure、build、test、all、gate、format、lint、artifacts、anim、
clean、run。

Build\package-megagrants.ps1 构建 release 预设与 Studio，把 Win64 演示与 Studio 上传包写到
Build/out/megagrants。

手动 CMake，从仓库根开始：

    cmake --preset dev
    cmake --build --preset dev
    ctest --preset dev

## 性能需求

CBL 以固定 60 Hz 内核 tick 运行，目标帧预算为 16.7 ms；动画、渲染与 GPU 蒙皮不计入内核预算。

| 项目 | 需求 |
|---|---|
| 内核单步 | 普通人形每角色每 tick 0.07-0.15 ms；复杂路径 0.15-0.35 ms；大型生物 0.12-0.25 ms |
| 参考测量 | 记录主机上平地每步 6.9-7.6 us，course 场景每步 31-38 us |
| 分配 | 内核单步内不得发生堆分配 |
| 每角色状态 | 压缩后不超过 64 KB |
| 共享 PCMF field | 不超过 2 MB |
| 接触基准 | P0 为每 actor 每 tick 0.15 ms；只有传入 `--enforce-contact-gate` 且超过 3 倍 P0 才硬失败 |

这些数字是实测值或规划参考，不是 CI 门禁。请按目标 CPU、编译器、构建类型与场景重新测量。完整协议见
[性能预算](Docs/Reference/PerformanceBudget.md)。

## 运行纯物理

    Build\run-demo.bat -Mode physics

省略 `--mode` 时 CBLDemo.exe 直接进入该层。该层以 Walk_Fwd_Loop 在平地上启动。物理面板选择任一创作片段；每次选择都会从片段第一帧重新开始。循环片段以
接触窗口测得的地面身体速度入场，一次性片段从静止开始。面板显示内核力、足底载荷、位移、速度、滑移与已提交
指令。F1 开关 HUD，R 重置，Ctrl+Q 退出。

## 工作台

    cd Tools
    npm install
    npm run dev

工作台分析 UAL 片段、编写接触行、生成并检查驱动档案库，并预览 CBL 回放。发布包随附 CC0 演示资产：启动器直接读取，双击 HTML 时选中解压文件夹即可。见 [Studio](Tools/README.md)。

## 验证

- Build\cbl.bat -Task build 构建内核、耦合层、测试与演示。
- CTest 注册 80 个条目；三个融合层探针是已知失败，一个探针跳过。纯物理与纯动画探针通过，CBLPcmlTests 有 45 个通过用例。见[已知失败](Docs/Testing/KnownFailures.md)。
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
