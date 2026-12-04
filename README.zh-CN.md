# 基于接触的运动系统（CBL）

<p align="center">
  <img src="Docs/Assets/showcase-fused.png" alt="CBL 参考演示" width="100%"/>
</p>

CBL 是一个与引擎无关的移动架构。移动设计师按动画、按肢体、按接触段填写一条带符号的接触行：起始延迟、以牛顿秒计的正向
冲量、投送窗口上的带符号曲线，以及制动行的反向段与分割。确定性内核解析活动行、接触载荷、摩擦锥、正向功率预算、身体级
过渡制动与碰撞，把它变成水平身体位移。物理耦合运动场生成的姿态，其相位跟随实际达到的速度。

内核是唯一的身体写入方。动画从不写身体状态，也不创作力。设计师写接触；身体速度是已投送净冲量的积分，不是控制器伺服
的目标。

## 为什么

动画优先的架构里，设计师填目标速度，控制器朝它伺服，片段靠变速掩盖差异。CBL 把顺序倒过来：设计师写接触冲量，
速度是净冲量的积分，因此是被观察出来的。垂直高度、朝向、碰撞与显示是记账通道，各自有明确的写入方与预算。

## 模型

| 问题 | CBL 的回答 |
|---|---|
| 身体位移从哪来 | 活动行经载荷、摩擦锥、功率预算、重力与碰撞后的带符号接触冲量。没有目标速度。 |
| 设计师怎么做出一个技法 | 按动画、肢体、接触段填写摩擦、起始延迟、冲量、曲线、制动与分割。 |
| 哪条行生效 | PCMF 选择活动动画与 Q16 权重；接触计划给出接触段索引与释放 tick；耦合层提交唯一的 DriveDirective。 |
| 推力指向哪里 | 行在角色坐标中创作的冲量向量，按身体朝向旋转；不是输入方向。 |
| 身体怎么停 | 过渡制动：接地且无输入或意图方向改变时，一个介质重力，按载荷分配，受身体动量上限约束，在驱动之前结算。 |
| 高度、朝向、碰撞呢 | 各自是记账通道，有唯一写入方与预算。高度是带抬升功的支撑计划；朝向是角账本；碰撞滑动单独记账。 |
| 动画做什么 | 姿态、相位、接触计划、锚点与提议指令。它读内核力，从不写力。 |

完整模型见[驱动模型](Docs/Architecture/DriveModel.md)，作者接口见[移动档](Docs/Reference/LocomotionProfile.md)。

## 架构

| 层 | 职责 | 代码 |
|---|---|---|
| 内核 | 规范状态、指令解析、接触预算与载荷、摩擦锥、驱动、过渡制动、功率、碰撞、高度与朝向记账、能量账本 | Cbl/Core、Cbl/Math |
| 耦合 | 运动契约、指令槽、预测、校正、计划与运动账本 | Cbl/Coupling |
| 动画 | 场、相位、模式、接触计划、姿态、力反馈、提议指令 | Cbl/Animation/Pcmf |

内核不链接动画后端。宿主可以在契约后面替换动画，而不改内核；见[宿主集成](Docs/Reference/HostIntegration.md)。

## 数据

| 文档 | 所有者 | 内容 |
|---|---|---|
| LocomotionProfile.toml | 移动设计师 | 按动画、肢体、接触段的一条带符号接触行：摩擦、起始延迟、冲量、曲线、制动、分割。 |
| ProjectConfig.toml | 技术美术 / 技术总监 | 角色、世界、分析设置，以及动画/肢体/接触段绑定。 |

烘焙把两份文档变成固定容量的 DriveBank。内核不解析文件，也不看名字；见[驱动档案库](Docs/Reference/LdfSchema.md)。
步幅、步频、支撑窗口与片段入场速度是运行时测量，不是创作字段。

## tick

    input -> intent -> directive -> contact -> resolve rows -> plants -> transition brake
          -> drive share -> cone -> gravity -> power -> forced -> integrate -> slide -> facing -> write
          -> query -> predict -> animation -> report -> correct -> commit -> snapshot

tick N 的指令在 N-1 结束时提交；N 的动画提议 N+1。内核从不读预测接触或草稿指令。见[帧流水线](Docs/Architecture/FramePipeline.md)。

## 环境要求

| 项 | 最低要求 |
|---|---|
| CMake | 3.24 以上 |
| C++ | C++20；Windows 上 MSVC 19.51 以上 |
| Ninja | 可选，preset 使用 |
| GPU | OpenGL 3.3 core |
| Git LFS | Demo/Assets 下的 GLB 需要 |
| 网络 | 仅首次配置，拉取 SDL3、glm、cgltf、stb、Dear ImGui、glad、GoogleTest、CNL 与 xxHash |

## 构建

    git lfs install
    git lfs pull
    Build\cbl.bat -Task all

Build\cbl.bat 是 Windows 上的入口。任务：configure、build、test、all、gate、format、lint、artifacts、anim、clean、run。

手动 CMake：

    cmake --preset dev
    cmake --build --preset dev
    ctest --preset dev

## 运行演示

    Build\run-demo.bat                          rem 菜单
    Build\run-demo.bat -Mode fused              rem 内核身体 + PCMF
    Build\run-demo.bat -Mode physics            rem 纯物理，一次一个片段
    Build\run-demo.bat -Mode physics -Terrain slope
    Build\run-demo.bat -Mode animation          rem PCMF 运动场层
    Build\run-demo.bat -Check                   rem 分层自检、重定向、日志与力校验、截图

物理层用完整 SourceClip 名称暴露 Studio 的 26 个演示片段。循环以片段接触窗口测得的身体地面速度入场；一次性片段从
静止开始。PCMF 场保留 20 个移动状态，展示层另外暴露转身与三个 Jog_Fwd_Enter 片段。见[演示](Docs/Implementation/Demo.md)。

三层都会在 Build/out/logs 下写 demo.log、input.log 与 ticks.csv，可用 --log-dir 改目录。

## Studio

Tools 是 CBL Parameter Studio：分析 UAL 片段、编写接触行、生成并检查档案库，以 CBL 回放预览角色，测量参考作为虚影。
见 [Studio](Tools/README.md)。

## 验证

构建与测试就是证据。当前树：

- CBL 用 Build\cbl.bat -Task build 构建。
- CTest 注册 79 个条目；三个演示探针是已知失败，一个探针跳过。见[已知失败](Docs/Testing/KnownFailures.md)。
- Studio 通过 typecheck、单元测试、生产构建、隔离检查与 CBL 预览端到端测试。见[测试](Docs/Testing/README.md)。

## 仓库结构

| 路径 | 内容 |
|---|---|
| Cbl | 内核、耦合契约与 PCMF |
| Demo | 参考演示、动画运行时与资产 |
| Tools | CBL Parameter Studio |
| Test | 单元、一致性、验收测试 |
| Benchmarks | 内核与宿主基准 |
| Docs | [文档](Docs/README.md)与论文 |
| Build | CMake 模块、批处理入口、生成物 |

## 文档

文档只描述当前架构：逐动画驱动行、指令、带符号曲线、身体级过渡制动、校正后的能量账本与定点驱动路径。当前树就是参考。
从[文档](Docs/README.md)开始。

## 许可

MIT，见 [LICENSE](LICENSE)。借用资产保留各自许可，见[借用组件](Docs/Reference/BorrowedComponents.md)。
