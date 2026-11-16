# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL 测试场景" width="100%"/>
</p>

CBL 是面向 3D 游戏的引擎解耦移动系统，由确定性接触/冲量内核、Motion Matching 动画运行时和类型化协同层组成。内核负责身体位移；动画运行时负责姿势选择、脚部接触与地面适配；协同层定义两边的所有权、时序与误差账本。

项目目标：在斜坡、台阶与凹凸地形上提供响应灵敏的角色移动，同时保持回放、回滚与宿主接入的确定性。

Demo 默认是**融合档**：动画 Lab 的呈现与 Motion Matching 运行时架在 CBL 内核上。身体位移只由已接地的脚产生，地形材质决定摩擦预算，逐趾/跟接触同时驱动接地门控与脚滑门禁。动画 Lab 与物理 Lab 是同一套构建的子集（`--mode animation`、`--mode physics`）。

## 设计

| 层 | 职责 | 代码 |
|---|---|---|
| Kernel | 规范化状态、权威、接触预算、摩擦、冲量、collide-and-slide | `Cbl/` |
| Animation | Motion Matching、inertialization、根运动、脚锁、地面重基 | `Animation/`；Demo 适配在 `Demo/Animation` |
| Coupling | `MotionQuery` / `MotionReport` / `MotionLedger`、固定 tick、1 tick 闩锁 | `Cbl/Core/Coupling`（契约 + 调度） |
| 融合位移 | 接地门控、地形摩擦、逐脚探针、滑移门禁 | `Demo/App/AnimationLab/Lab/LabKernel.*` |

内核提供 48 字节量化状态、固定频率调度、带摩擦锥的接触预算、能量投影、回放哈希、C ABI 与 LDF 数据格式。动画运行时采用 57 维 Motion Matching 特征（39 基础 + 18 环境）、确定性 AABB 搜索、inertialization 过渡、两骨脚锁与先埋后抬的地面重基；参考宿主始终运行 Motion Matching。协同层由契约、调度与账本组成。

## 内核功能

- 确定性接触/冲量内核，固定 60 Hz 物理与整数 tick 调度。
- 权威授权、优先级仲裁与逐通道门控。
- 接触预算：法向载荷含坡度余弦、摩擦锥、各向异性摩擦、吸引接触。
- 法向 / 切向分解（规范 §9.4.1）：坡面驱动沿切平面施加，重力切向分量前馈，请求先按静摩擦锥封顶；支撑只做法向约束，抬升功入账。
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
- 奔跑：UAL 的 8 向 Jog 循环手动接入，Shift 使用连续 8 向混合；Run/Jog 起止片段存在时播放，UAL 没有则用循环+加速斜坡。Sprint 动画已从 Animation Lab 移除（源 GLB 保留），RM 下奔跑改输入积分，Walk/Turn 仍消费根位移。
- Run 固定 1× 播放：前向/反向 Jog/Run 片段始终按 authored 速率推进，与身体速度无关。加速、减速、制动或低牵引地面只改变位移，不再让动画变慢或变快。身体仍是 Jog 的 2.81 m/s（左向 1.43）。侧移 Jog 以主发力脚（A 左腿、D 右腿）为速度基准：主脚实测 1× 接触速度作为侧移目标（左≈2.59、右≈2.97 m/s），动画仍按 authored 1× 播放；主脚发力时副腿悬空。
- **1× MM 方向过渡**：旧宿主用“旧主片段 authored / 新目标速度”补偿，W→S 会把播放率抬到 1.84×；现在整个过渡按 authored 速率播放。W↔S 在输入当 tick 就向接触脚请求新方向力；A↔D 保留已验证的零请求急停保持段。
- **原地转身**：站立时控制器不写身体 yaw，身体角度只由 Turn 片段的 root motion 改变。≤45° 只扭头/腰（脚不动、鞋底滑移 ≤1 mm/s），45°–133° 完整播 Turn90，>133° 完整播 Turn180；剩余角限幅 45° 交给头/腰，不再把 68° 压到脊柱上。

## 协同层设计

- 类型化下行查询与上行报告：固定容量、量化字段。
- 1 tick 闩锁、权限模式、残差账本、回退路径。
- 身体空间高度请求与姿态空间偏移分离。

## 接触驱动位移

融合档把内核作为身体位置的唯一写者（规范 §1、§9）。移动是**发力驱动**的：腿蹬地、地面把力传回来，身体只按接触能承载的那部分加速。

1. **表面数据**：材质只存一个 **SurfaceId**；全局表每个 ID 三个数——静摩擦 μ_s、动摩擦 μ_k、阻力比 ρ。这是 AAA 的通行做法（Source 的 `surfaceprop` + `surfaceproperties.txt`；UE 的 Physical Material + `SurfaceType`）。
2. **力拆分**（逐接触点，按 N_k 份额）：脚下粘着时 `T = min(F_req, μ_s·N)`；超过则 `T = μ_k·N`，多出的 `F_slip = F_req − T` 进腿、不进身体。`R = ρ·N` 是地面阻力。只有 `F_body = max(0, T − R)` 加速身体。
3. **支撑门控**：只有内核确认、且动画帧标注 Support 的脚能发力；摆动脚不能推。
4. **播放率**：Walk 走距离匹配；Run/Jog **固定 authored 1×**（平地与坡上巡航都一样），
   坡上只有**起步段**按 `ratio = |v_h|/GaitTarget` 重定时（下限 0.55×，到速后回到 1×）——
   切向加速度上限是 `μ_s·g·cosθ − g·sinθ`，起步那 1.5–2.6 s 若仍 1× 就成了"原地蹬腿"。
   坡上摆动脚首次接地即锚定并算支撑相。输入与接触物理解释身体位移，不再反过来重定时动画。
5. **制动**：被动摩擦锥之外，触地脚以 `μ_b=0.70` 施加反向制动冲量；腿没有推进时，脚一接触地面就吃掉旧惯性。运行时脚锁**关闭**——它只会把误差吸成腿的拉伸（显示姿态加速度 285 m/s²），不解决根因。
6. **逐通道锚点驱动**（规范 §4 5.4b）：总主动冲量按各探针净推进份额拆开，施加在接触锚点上；内核输出 `TActive = Σ r×J`（实测起步加速 0.05–0.92 N·m）。偏航积分还没接——Demo 的朝向仍由输入驱动。
7. **滑移健康度**（规范 §13.6）：代码位移 / 支撑脚动画行程，每秒比较一次，必须落在 ±5%。
8. **地面跟随**：身体高度取**支撑面**，不取包含层胶囊的底部球面。可站立面（法线 n·up ≥ 坡度上限）与顶面在台阶高以内的低障碍不阻挡水平扫掠；扫掠之后向下探一次支撑面，再按落差**分档跟随**：≤4 cm（坡面）直接贴，更大落差（踏面 / 台阶）按 120 ms 低通摊开。于是身体是**连续函数**、踏面是离散的——走楼梯时身体停在两级之间的过渡上（“先埋后抬”里埋的那一半由低通给出），每只脚再各自被 IK 抬回自己的支撑面；探到踏面棱（法线不可站立）时保持接地，不会把一整级在单帧里吸上去。地面跟随时内核的盲抬步被关掉，避免两条抬步路径互相打架。陡坡、墙与高台照旧阻挡。配置在 `Cbl/Host/Backend` 的 `DemoGroundFollowConfig`，门禁是 `--fused-terrain-probe`。

`--contact-probe` 实测（MSVC dev，60 Hz）：无支撑却产生主动冲量的 tick = 0；净推进严格递减 沥青 7.06 > 湿草 4.02 > 沙地 1.67 > 冰面 0.98 m/s²；§13.6 比值（分母 = 支撑脚动画行程）1.000、0 个窗口报警（逐方向探针 0.967–1.112）；承重脚世界滑移作为诊断（均值 0.11 m/s、P95 0.77–0.82）；停车滑行约 11 cm。前向奔跑探针 `--sprint-probe`：身体 2.81 m/s，`SPRINT_PLAYBACK min=1.000 max=1.000`（加速与巡航全程 1×）。`SPRINT_SLIP` 改为诊断：1× 下 authored 支撑脚行程仍大于 2.81 m/s 的身体速度，报告的世界滑移约 2.9 m/s；动画不再靠降速去补偿。动画侧与 AnimLab 一致：8 向 `maxAngleError` 0.047（`CONTINUOUS_OK`）、移动转身 `bodyVelAngle` 0.04、快速反向 `pairError` 0.000。单 tick 成本：平地 30–34 µs、课程地形 95–105 µs。

地形实测（`--fused-terrain-probe`，300 tick 直行，60 Hz）：平地 5.20 m；12°/22°/32° 坡 5.18/5.23/5.22 m，单 tick 抬升 3.9/7.3/11.5 mm——理想坡升是 3.8/7.2/11.1 mm，身体精确贴着坡面走而不是上下振荡；**身体**单 tick 最大 3.9/7.3/11.5 mm、**可见高度**（身体 + 显示根偏移）6.3/14.6/18.5 mm，与理想坡升同量级；0.18 m 楼梯上到 1.08 m 平台，身体单 tick 最大 39 mm（修复前是一整级 180 mm）、下行 39 mm/tick；0.20 m 高台台阶同样是 39 mm（修复前 200 mm）；冲刺撞 0.45 m 障碍挡在面 − 半径处、竖向阶跃 5.6 mm（修复前被盲抬 0.30 m 再摔回）；0.20 m 高台台阶上到 1.20 m；50° 对照坡与墙仍在原处挡住。

已知边界：逐接触点 `J_k`/力矩（规范 §5.4b）尚未实现——主动冲量仍是身体级，推腿转向不会涌现；Run/Jog 有意固定 1×，所以 authored 支撑脚行程与 2.81 m/s 的身体速度在脚下并不一致；要消掉这个残差，需要资产重定向、落脚规划或逐脚锁定，而不是让播放率跟速度变。

数据库现在预计算了冲量求解所需的接触契约（v10）：每个支撑段记录最低鞋底点、鞋底材料点速度（踝线速度 + ω×r）、踝线速度、相对根速度的逐帧前馈，以及按**实际接触时长**归一化的前摇；`MotionDatabase::FindContactFrame` / `FindContactEvent` 可直接查表。融合 Demo 的 Run/Jog 非侧移已改读预处理 `ContactEvent` 的平均根速度；Walk/侧移、转向与逐肢体冲量求解仍用 `MotionFrame::Feet[]` 与速度伺服。把全部接触目标直接灌进冲量求解的原型在平地实测锚点漂移均值 0.1–2.8 cm，但 A/D、侧向 Jog 与方向门禁出现回归，因此未作为默认路径。

## 状态

| 部分 | 状态 |
|---|---|
| 内核 M0 | 完成；测试与退出门槛通过 |
| 内核 M1 宿主后端 | `Cbl/Host/Backend` 已实现 |
| 动画采样器 | `Demo/Animation/AnimationPlayer` 已实现；可接收运行时外部姿态 |
| 动画运行时 | `Animation/` 已实现：57 维 MM、AABB、inertialization、脚锁、地面重基、根账本；Demo 始终运行 MM |
| 协同契约 | 量化 `MotionQuery` / `MotionReport` / `MotionLedger` / `HeightRequest` 与 `CouplingScheduler`（闩锁、对账、模式迟滞）已实现；Demo 接线属 Stage C |
| 融合演示 | 默认 Demo：内核力驱动位移、表面表（μ_s/μ_k/ρ）、§13.6 滑移比 |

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
Build\run-demo.bat                            # 默认融合档：动画 Lab + CBL 内核
Build\run-demo.bat -Mode animation            # 纯动画子集（输入积分位移）
Build\run-demo.bat -Mode physics              # 纯物理子集（窗口）
Build\run-demo.bat -Mode physics -Headless --frames 600 --hash-every 60
Build\run-demo.bat -Check            # 探针 + 截图，不开窗口
~~~

| 模式 | 内容 | 文档 |
|---|---|---|
| 默认（融合） | 动画 Lab + Motion Matching + CBL 内核：力驱动位移、表面表（μ_s/μ_k/ρ）、§13.6 滑移门禁 | [Demo.md](Docs/Implementation/Demo.md)、[DemoArchitecture.md](Docs/Implementation/DemoArchitecture.md) |
| `animation` | 动画子集：UAL1/UAL2 Motion Matching、脚锁、地面重基、输入积分位移 | [AnimationLab.md](Docs/Testing/AnimationLab.md) |
| `physics` | 物理子集：胶囊代理 + 接触求解；`--headless` 打印 `StateHash` | [PhysicsLab.md](Docs/Testing/PhysicsLab.md) |

脚本化调用：`Build\cbl.bat -Task run -Mode animation`。

交互运行默认打开 Dear ImGui 调试面板（F1 隐藏）：叠加层开关、逐片段逐腿的内核发力调参
（N / s / deg / μ / 滑移门限）、性能折线图与物理/脚部滑移解析。面板随窗口缩放；片段列表
只含运动图实际接入的片段（Jump/Land/Roll/Swim/Crouch 不出现）。`Esc` 只收起面板，`Ctrl+Q` 退出；
见 [DebugUi.md](Docs/Implementation/DebugUi.md)。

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
| `Cbl/Core/Coupling` | 契约、调度、gait state、闩锁、姿态偏移账 |
| `Cbl/Math` | 量子、量化、定点算术 |
| `Cbl/Abi` | 稳定 C ABI 门面 |
| `Demo/` | 参考宿主：`Kit/`（共享窗口/渲染/场景，`CBLDemoKit`）、`Animation/`（播放、动作适配、足部探针拟合）+ `Asset/`、`App/{AnimationLab,PhysicsLab}`；融合档由 Animation Lab 承载（`Lab/LabKernel`、`Lab/LabProbesContact`） |
| `Test/` | 内核、验收、宿主、框架测试 |
| `Benchmarks/` | 内核微基准 |
| `Docs/` | 文档 |
| `Build/` | 构建系统辅助：CMake 模块、构建/运行/格式/规范检查脚本、生成物 `out/` |

## 测试

~~~cmd
Build\cbl.bat -Task test            # 64 项
Build\cbl.bat -Task gate            # clang-cl 严格告警门禁
Build\cbl.bat -Task format -Fix     # clang-format 23.1.2 基准
~~~

融合位移门禁：`CBLDemoContactProbe`（平地，门控 + 滑移）、`CBLDemoContactProbeCourse`（课程地形）、`CBLDemoFusedDirectionProbe`（`--direction-probe`：逐方向滑移、姿态抖动与播放率对齐）、`CBLDemoFusedQuickStopProbe`（`--quick-stop-probe`：反向输入的急停制动，制动段保持 Walk）、`CBLDemoDirectionPredictionProbe`（WASD 换向直线预测、转视角圆弧预测）、`CBLDemoPredictionTrackProbe`（预测的 0.2–1.2 s 路径必须等于实际位移）、`CBLDemoFusedCameraTurnProbe`（Lean 快速转向不降速、支撑脚横向速度与滑移）、`CBLDemoInputBufferProbe`（WA→S 松键噪声、土狼时间、A→D 直切）、`CBLDemoJitterProbe`（快速 A/D 来回不得产生位移、保持 Walk、不退回 0.2×）、`CBLDemoFusedStartProbe`（Idle→Walk 当帧选中、种植脚 <1.2 m/s）、`CBLDemoFusedOppositeProbe`（键盘对按与快速反向保持 Walk/连续层）与 `CBLDemoFusedStopProbe`（松键及时回 Idle、不掉 0.2×、不产生姿态跳变）。套件、验收矩阵与实测：[Docs/Testing.md](Docs/Testing.md)。

## 许可

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
