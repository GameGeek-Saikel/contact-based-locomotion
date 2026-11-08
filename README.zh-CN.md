# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL 测试场景" width="100%"/>
</p>

CBL 是面向 3D 游戏的引擎解耦移动系统，由确定性接触/冲量内核、Motion Matching 动画运行时和类型化协同层组成。内核负责身体位移；动画运行时负责姿势选择、脚部接触与地面适配；协同层定义两边的所有权、时序与误差账本。

项目目标：在斜坡、台阶与凹凸地形上提供响应灵敏的角色移动，同时保持回放、回滚与宿主接入的确定性。

## 设计

| 层 | 职责 | 代码 |
|---|---|---|
| Kernel | 规范化状态、权威、接触预算、摩擦、冲量、collide-and-slide | `Cbl/` |
| Animation | Motion Matching、inertialization、根运动、脚锁、地面重基 | `Animation/`；Demo 适配在 `Demo/Animation` |
| Coupling | `MotionQuery` / `MotionReport` / `MotionLedger`、固定 tick、1 tick 闩锁 | `Cbl/Core/Coupling` 种子 |

内核提供 48 字节量化状态、固定频率调度、带摩擦锥的接触预算、能量投影、回放哈希、C ABI 与 LDF 数据格式。动画运行时采用 57 维 Motion Matching 特征（39 基础 + 18 环境）、确定性 AABB 搜索、inertialization 过渡、两骨脚锁与先埋后抬的地面重基；参考宿主用 `--mm` 启动。协同层由契约、调度与账本组成。

## 内核功能

- 确定性接触/冲量内核，固定 60 Hz 物理与整数 tick 调度。
- 权威授权、优先级仲裁与逐通道门控。
- 接触预算：法向载荷含坡度余弦、摩擦锥、各向异性摩擦、吸引接触。
- collide-and-slide：台阶、teleport、支撑帧。
- 能量预算投影：制动优先。
- 回放帧、状态哈希、回滚、黄金向量、tick 率矩阵。
- 稳定 C ABI：C#、GDScript、Rust、引擎插件。
- LDF：运动模式、转向曲线、冲量档、介质。

## 动画运行时设计

- 57 维 Motion Matching 数据库、AABB 搜索、inertialization 过渡。
- 环境特征：2D 足迹椭圆、障碍罚函数、高度提示。
- 长时程查询：20/40/60 帧未来区间。
- Learned Motion Matching 压缩：projector、stepper、decompressor。
- 两骨脚锁：世界锚点与释放规则。
- 先埋后抬：斜坡、台阶、移动平台。
- 根运动提取与 1 tick 上行报告。
- 奔跑：优先 Run_Start/Loop/Stop，其次 Jog_Fwd_Loop；Run/Jog 的起止片段存在时播放，UAL 没有奔跑起止则用循环+加速斜坡。Sprint 资产独立保留，默认不作为 Shift 步态；宿主标签覆盖 + 选择锁，RM 下改输入积分，Walk/Turn 仍消费根位移。

## 协同层设计

- 类型化下行查询与上行报告：固定容量、量化字段。
- 1 tick 闩锁、权限模式、残差账本、回退路径。
- 身体空间高度请求与姿态空间偏移分离。

## 状态

| 部分 | 状态 |
|---|---|
| 内核 M0 | 完成；测试与退出门槛通过 |
| 内核 M1 宿主后端 | `Cbl/Host/Backend` 已实现 |
| 动画采样器 | `Demo/Animation/AnimationPlayer` 已实现；可接收运行时外部姿态 |
| 动画运行时 | `Animation/` 已实现：57 维 MM、AABB、inertialization、脚锁、地面重基、根账本；`--mm` Demo 接入 |
| 协同契约 | 设计完成；`AnimGaitState` + 1 tick 闩锁种子已实现 |

## 平台

| 平台 | 验证 |
|---|---|
| Windows x64 | MSVC；Demo 与内核测试 |
| Linux x64 | CI；GCC 内核测试 |
| macOS | CI；clang 内核测试 |

## 环境

| 项 | 版本 |
|---|---|
| CMake | 3.24 或更新 |
| C++ | C++20；Windows 上验证 MSVC 19.51+ |
| Ninja | 可选；预设使用 |
| GPU | OpenGL 3.3 core |
| Git LFS | 克隆 `Demo/Assets` 的 GLB 资产需要（先执行一次 `git lfs install`） |
| 网络 | 首次配置需要网络（SDL3、glm、cgltf、stb、ImGui、GoogleTest、CNL、xxHash、glad） |

## 构建

克隆前确保 Git LFS 可用；若 `Demo/Assets/*.glb` 变成指针文本，执行 `git lfs pull`。

Windows：

~~~cmd
Build\cbl.bat -Task all
~~~

Windows 侧入口全部是批处理（不经过 PowerShell 执行策略，双击或任意 shell 都能跑）；
源码模式扫描的规则实现是跨平台的 Python，CTest 在 Linux/macOS 上也跑它。细节见 `Build/README.md`。

手动 CMake：

~~~bash
cd Build
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
~~~

## 运行 Demo

双击 `Build\run-demo.bat` 出现菜单，也可以直接指定模式：

~~~cmd
Build\run-demo.bat                            # 菜单：集成 / 纯动画 / 纯物理 / 自检
Build\run-demo.bat -Mode animation            # 纯动画
Build\run-demo.bat -Mode physics              # 纯物理（窗口）
Build\run-demo.bat -Mode physics -Headless --frames 600 --hash-every 60
Build\run-demo.bat -Check            # 7 项探针 + 截图，不开窗口
~~~

| 模式 | 内容 | 文档 |
|---|---|---|
| `integrated` | 内核角色 + Motion Matching + 协同桥 | [Demo.md](Docs/Implementation/Demo.md) |
| `animation` | UAL1/UAL2 Motion Matching、脚锁、地面重基 | [AnimationLab.md](Docs/Testing/AnimationLab.md) |
| `physics` | 胶囊代理 + 接触求解；`--headless` 打印 `StateHash` | [PhysicsLab.md](Docs/Testing/PhysicsLab.md) |

脚本化调用：`Build\cbl.bat -Task run -Mode animation`。

## 接入

| 消费者 | 入口 |
|---|---|
| C++ 宿主 | `#include <Cbl/Cbl.h>` |
| C ABI 宿主 | `#include <Cbl/Abi/CblAbi.h>` |
| 引擎宿主 | [Docs/HostIntegration.md](Docs/HostIntegration.md) |

## 文档

| 主题 | 文档 |
|---|---|
| 架构总览 | [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) |
| 内核 | [Docs/Architecture/Kernel.md](Docs/Architecture/Kernel.md) |
| 内核规范 | [CBL架构实现规范.md](CBL架构实现规范.md) |
| 动画运行时 | [Docs/Architecture/Animation.md](Docs/Architecture/Animation.md) |
| 动画实现 | [Docs/Implementation/AnimationRuntime.md](Docs/Implementation/AnimationRuntime.md) |
| 协同层 | [Docs/Architecture/Coupling.md](Docs/Architecture/Coupling.md) |
| 帧管线 | [Docs/Architecture/FramePipeline.md](Docs/Architecture/FramePipeline.md) |
| 宿主接入 | [Docs/HostIntegration.md](Docs/HostIntegration.md) |
| C ABI | [Docs/CAbi.md](Docs/CAbi.md) |
| 测试 | [Docs/Testing.md](Docs/Testing.md) |
| 调研 | [Docs/Research/README.md](Docs/Research/README.md) |
| 内核数学审计 | [Docs/Research/kernel-math-audit.md](Docs/Research/kernel-math-audit.md) |
| 动画场景与已知问题 | [Docs/Research/animation-industry-bugs.md](Docs/Research/animation-industry-bugs.md) |
| 路线图 | [Docs/Roadmap.md](Docs/Roadmap.md) |

完整文档索引：[Docs/README.md](Docs/README.md)。

## 仓库布局

| 路径 | 内容 |
|---|---|
| `Cbl/` | 引擎解耦内核库；安装目标 |
| `Animation/` | 引擎解耦动画运行时：数据库、搜索、姿态、脚锁、地面重基 |
| `Bridge/` | MotionReport → AnimGaitState 协同桥 |
| `Cbl/Core/Contacts` | 快照、探针、支撑、预算、求解、slide |
| `Cbl/Core/Locomotion` | 权威、输入归并、意图、冲量档 |
| `Cbl/Core/Physics` | 状态、工位层、介质、能量、积分器 |
| `Cbl/Core/Coupling` | Gait state、闩锁、姿态偏移账 |
| `Cbl/Math` | 量子、量化、定点算术 |
| `Cbl/Abi` | 稳定 C ABI 门面 |
| `Demo/` | 参考宿主：`Kit/`（共享窗口/渲染/场景，`CBLDemoKit`）、`Animation/` + `Asset/`（宿主胶水）、`App/{Integrated,AnimationLab,PhysicsLab}` |
| `Test/` | 内核、验收、宿主、框架测试 |
| `Benchmarks/` | 内核微基准 |
| `Docs/` | 文档 |
| `Build/` | 构建系统辅助：CMake 模块、构建/运行/格式/规范检查脚本、生成物 `out/` |

## 测试

~~~cmd
Build\cbl.bat -Task test
~~~

套件、验收矩阵与实测：[Docs/Testing.md](Docs/Testing.md)。

## 许可

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
