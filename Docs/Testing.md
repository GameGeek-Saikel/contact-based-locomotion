# 测试

Cbl 与 Demo 的测试命令、目标与验收来源。

## 命令

~~~cmd
Build\cbl.bat -Task test
~~~

当前全量 64 项（`ctest --preset dev`）：每个测试目标一项，Demo 探针与基准各占一项。

CTest 的粒度是**测试目标**而不是 gtest 用例：断言在目标进程内全部执行，失败信息照常输出。
排查单个套件/用例时直接带过滤键运行目标：

~~~cmd
Build\out\dev\Test\CBLKernelTests.exe --gtest_filter=CouplingContract.*
Build\out\dev\Test\CBLKernelTests.exe --gtest_filter=GoldenVector/FixedPoint.*
~~~

需要 CTest 级逐用例并行时用 `-DCBL_GTEST_PER_CASE=ON` 重新配置，恢复逐用例注册。
测试目标带 CTest 标签（`kernel`、`animation`、`acceptance`、`demo`、`bench`、`physics`），
可用 `ctest --preset dev -L kernel` 收窄。

融合位移门禁：

~~~cmd
Build\out\dev\Demo\CBLDemo.exe --contact-probe --scene full
Build\out\dev\Demo\CBLDemo.exe --contact-probe --scene course
Build\out\dev\Demo\CBLDemo.exe --direction-probe --scene flat
Build\out\dev\Demo\CBLDemo.exe --fused-terrain-probe --scene course
~~~

CMake：

~~~bash
cd Build
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
~~~

Demo 冒烟：

~~~bash
Build\out\dev\Demo\CBLDemo.exe --frames 3 --hidden
~~~

动画 Lab：

~~~cmd
Build\cbl.bat -Task run -Mode animation
Build\cbl.bat -Task run -Mode animation --headless --frames 10
Build\cbl.bat -Task run -Mode animation --monkey --seed 1
~~~

## 目标

| 目标 | 覆盖 |
|---|---|
| `CBLKernelTests` | 内核单元、接触、积分、回放、宿主一致性、Coupling、LDF、形态；`HostBackend.GroundFollow*` 覆盖坡面高度跟随、台阶跨越、陡坡阻挡、台沿限速下落与开关 A/B；`SupportImpulse*` 覆盖坡面法向 / 切向分解（切向只被重力改变、水平进度 = v·cosθ、抬升功 = m·g·Δh）；`GroundFollowBlocksRampFromBelow` 覆盖从坡面下方钻入的拒绝 |
| `CBLAcceptanceTests` | M0 退出门槛、搜索器攻击、连跳、鲁棒性 |
| `CBLFrameworkTests` | 工程框架与依赖 |
| `CBLAnimationTests` | 动画数据库、搜索、过渡、脚锁、重基、运行时与上行桥 |
| `CBLPhysicsLabTests` | 纯物理 Lab：确定性、方向、台阶、斜坡网格查询 |
| `CBLCAbiCSmoke` | C ABI 头文件由 C 编译器编译 |
| `GtestSuites` | 读各测试目标的 `--gtest_list_tests`，断言关键套件没有静默消失（注册粒度改为每目标一项后的清单守卫） |
| `GoldenVectorFixedPoint` | 定点黄金向量（`GoldenVector/FixedPoint.*`）：跨平台逐位一致的外部证据 |
| `CBLKernelBench` | 单步成本、AoS 吞吐、多线程扩展性 |
| `CBLAnimationBench` | 动画 DB 构建、AABB 搜索、长时程搜索、单 tick；222 帧与 3552 帧两档 |
| `CBLPhysicsLab` | 纯物理 headless CLI；固定 tick、脚本、StateHash |
| `CBLDemo --mode physics` | 纯物理可视化：胶囊、探针、支撑点；人工观察用 |
| `CBLDemo --mode animation` | 动画子集：UAL1+UAL2 Motion Matching、WASD/C&S、轨道相机、默认测试地形 |
| `CBLDemo`（默认） | 融合档：动画 Lab + 内核位移；力驱动、表面表（μ_s/μ_k/ρ）、§13.6 滑移门禁 |
| `CBLDemoLabTuningTests` | 不加载资产/不开窗口：逐腿发力调参默认值、重置后片段数不变、逐腿访问器不越界、连接性过滤排除 Jump/Land/Roll/Swim/Crouch/Sprint |
| `CBLDemoContactProbe` | `--contact-probe --scene full`：无接地零推进、四种材质到 0.9 m/s 的 tick 数递增、累计脚滑 ≤ 5% |
| `CBLDemoContactProbeCourse` | `--contact-probe --scene course`：同一门控在楼梯/坡/障碍地形上通过 |
| `CBLDemoFusedTerrainProbe` | `--fused-terrain-probe --scene course`：位移层 + 脚部地形门禁——12/22/32° 坡按**走路、冲刺、下坡冲刺**三档检查单 tick 抬升 = 理想坡升、**可见高度**（身体 + 显示根）同量级、全程接地；水平进度按沿坡速率验收（上坡 `0.90–1.20·flat·cosθ`，下坡 `≤1.30·flat`，冲刺瞬态 `≥0.55·flat·cosθ`，下坡冲刺 `≤1.60·flat`）；坡上播放率必须跟实际水平速度（walk 均值 `<0.99×` 沿坡目标）；坡面 9 条路径（上/下/**下冲刺**/冲刺/贴边/横移上/横移下/**屋脊横穿**/斜向）的脚部读数为硬门禁；0.18 m 楼梯与 0.20 m 高台台阶能上（身体逐 tick 落到实测踏面、可见高度 ≤ 4 cm、支撑脚残差 ≤ 6 cm、支撑腿伸直比 ≥ 0.55）、下楼梯逐级落；冲刺上/下楼梯可见阶跃 ≤ 7 cm（竖向爬升率的物理下界）；冲刺撞 0.45 m 障碍必须挡住且不起坡（"盲抬后摔回"的回归）；50° 对照坡与墙仍被挡住。读数里的 `knee`/`jumps` 是显示姿态膝关节单帧步长及其 >0.20 m 的帧数（腿部抽动**硬门禁**，全部坡档必须为 0），`alignJumps` 是脚掌朝向法线 >10° 的单帧翻转帧数；探针失效帧由 `SupportMemorySeconds` 的支撑记忆保持连续（见 [grounding-and-slopes.md](Research/grounding-and-slopes.md)） |
| `CBLDemoFusedDirectionProbe` | `--direction-probe --scene flat`：W/A/S/D 与四个斜向逐向检查位移方向、支撑脚世界滑移、关节步长/加速度、片段切换/过渡、§13.6 比值与播放率对齐（“只有前进正常”的回归门禁） |
| `CBLDemoFusedQuickStopProbe` | `--quick-stop-probe --scene flat`：A 走稳 → D，制动保持段内新方向速度为 0、方向层在刹停后才转；换向后保持 Walk、Idle 0、方向过渡固定 1×、关节步长 <0.12 m；`--no-reverse-brake` 对照必须在旧动量大时转向 |
| `CBLDemoDirectionPredictionProbe` | `--direction-prediction-probe --scene flat`：WASD 换向目标固定、方向跨度 <0.05 rad；按住方向以 2 rad/s 转视角的预测弯成圆弧（0.81 rad）；10 rad/s 快甩的预测跨度被 `PredictionTurnRate` 限幅在 <3.2 rad（1.06 rad） |
| `CBLDemoPredictionTrackProbe` | `--prediction-track-probe --scene flat`（转视角后停手）：前向预测（青色曲线）必须等于角色 0.2–1.2 s 后真正走到的位置；直线 walk/run 与四个转视角/快甩场景均 <0.30 m |
| `CBLDemoFusedCameraTurnProbe` | `--camera-turn-probe --scene flat`：按住方向转视角（走路 4/10、奔跑 1.5/4/10 rad/s 与 90° 急转）：Lean 快速转向、不降速；奔跑保持 5.40–5.51 m/s、播放率 1.00、转速 1.5–2.5 rad/s、Lean 0.90–1.00、身体-速度夹角 ≤0.05、支撑脚横向 0.06–0.12、驱动脚滑移 P95 0.14–0.22；走路转速 1.78–1.80 rad/s（最小转弯半径 0.60 m）、横向 ≤0.57 |
| `CBLDemoInputBufferProbe` | `--input-buffer-probe --scene flat`：WA→S 的 W 过渡不进入移动、全松 3 帧不掉 Idle、A→D 一次直切并起 0.18 s 过渡 |
| `CBLDemoJitterProbe` | `--jitter-probe --scene flat`：快速 A/D 来回（周期 1/2/4/8 tick）的净位移 <0.12 m、主动冲量接近 0、连按时保持 Walk/Idle 0、方向过渡固定 1×、关节步长 <0.16 m；`Blocked=1` 且速度 2.0 m/s 时 Idle 0，速度 0.10 m/s 时 Idle 1；平地无碰撞会清 Blocked，真实碰撞连续 0.10 s 才置位；走稳后快速 A/D 只再滑 <0.35 m；奔跑 W/S 交替在输入当 tick 按新方向发力，末速可非零但不得跑飞，WA/WD 继续行进且 Idle 0 |
| `CBLDemoFusedStartProbe` | `--start-probe --scene flat`：融合档 Idle 按 W，Walk 首次选中 ≤2 tick、选中前位移 <0.05 m、起步种植脚 <1.2 m/s；首次 Stance 前位移 <0.02 m、主动加速度 ≈0（<0.05 m/s²） |
| `CBLDemoFusedOppositeProbe` | `--opposite-probe --scene flat`：融合档 WD→WA 与 W/S、A/D 快速来回；Walk/连续层 >95%、片段切换 ≤1、关节步长 <0.12 m |
| `CBLDemoFusedStopProbe` | `--stop-probe --scene flat`：融合档满速行走后松键，播放率随速度线性下降、速度 <0.20 m/s 后 Idle ≤12 tick、关节步长 <0.12 m |
| `CBLAnimationLabMonkey` | 猴子测试（MM）：模拟 WASD/相机转向，校验 Idle、4 个 cardinal Walk、四种 Turn 与位移 |
| `CBLAnimationLabMonkeyRootMotion` | 猴子测试（`--rm`）：根位移消费、RM Walk 与 Turn |
| `CBLAnimationLabMonkeyCustomModel` | `--model UAL1.glb`：仍加载默认 UAL2 supplement |
| `CBLAnimationLabHeadlessFullScene` | `--scene full`：完整场景加载与逐脚支撑面 trace |
| `CBLAnimationLabHeadlessCourse` | `--scene course`：地形测试场加载与推进 |
| `CBLAnimationLabTerrainProbe` | `--terrain-probe`：墙/低障碍/楼梯/坡/高台/窄梁的位移、支撑面与坡度门限 |
| `CBLAnimationLabMovingTurnProbe` | 移动转向：W 保持移动，相机 180° 甩动，校验分档转向速率、153° 响应 ≤ 54 tick、上身先导/步频加成、方向 Walk 与 `turnMoving=0` |
| `CBLAnimationLabCameraFollowProbe` | `--camera-follow-probe`：台阶 0.18 m / 平台落差 1.2 m 的相机竖直跟随平滑，断言单 tick 位移、残余与过冲 |
| `CBLAnimationLabSprintProbe` | `--sprint-probe`：W→Shift+W→松 Shift→重新奔跑→全停，校验进入 Jog 8 向连续 Run、90° 换向时 `idle_run=0`、骨盆横向膝/踝扭转、直接回 Walk 与 Idle 收尾；融合档另检查前向 `SPRINT_PLAYBACK` 1×（`SPRINT_SLIP` 仅诊断） |
| `CBLAnimationLabSprintProbeRootMotion` | `--sprint-probe --rm`：RM 资产下 Jog 改输入积分，正向 2.8 m/s、左向 1.43 m/s、8 向连续层与生命周期仍通过 |
| `--replay --trace-ground`（扩展） | 逐 tick 现在同时打印内核读数：`k v=`（身体速度）、`lat`（相对朝向的侧向速度）、`wish`/`wang`（意图与速度夹角）、`n`（支撑法线）、`sd`（SlopeDrive）、`sfo`、`bc`/`cn`（预算点与载荷）、`st`（支撑脚数）——坡上"横飘"只能靠这几个量区分是驱动方向、摩擦预算还是腾空段 |
| `CBLDemoFusedTerrainProbe`（坡上奔跑/行走新增列） | `--fused-terrain-probe` 的 slope 档每行新增 `pbr=`（生效播放率）、`knee=`/`jumps=`（显示姿态膝关节模型空间单 tick 步长及其 >0.20 m 的帧数）、`lat=`/`drift=`（身体侧向速度与整段侧向位移）；`pass=walkUpBack` 从坡远端平地朝 −X 走上背面，`drift` 门禁 0.32 m（目标 0.10，见 [grounding-and-slopes.md](Research/grounding-and-slopes.md)） |
| `CBLDemoFusedSprintProbe` | 融合档同一条冲刺路径：接触门控/表面速度必须让正向身体到 ≈5.5 m/s（支撑相测速），左冲刺按 Jog 左向片段 ≈2.6 m/s 对齐，换向不闪 Idle；前向/反向平地 Run 固定 1×（`SPRINT_PLAYBACK min=1.000 max=1.000`）；坡上 Run/Jog 巡航仍 1×、只有起步段重定时（`pbr` 均值/最小值），摆动脚首次接地即锚定并算支撑相，侧移目标速度由主发力脚支撑速度给出（左≈2.59 / 右≈2.97 m/s，动画 1×；`SPRINT_SIDE dominant≈0.26/0.56`），`SPRINT_SLIP` 仅诊断 |
| `CBLDemoFusedSpeedSlipProbe` | 逐方向跑步脚滑门禁：按 authored Support 相位门控落脚窗口，测**踝关节**世界漂移（鞋底点会被脚掌滚动放大）；预算 Walk 均值 ≤0.20 / 峰值 ≤0.30 m、Jog ≤0.30 / ≤0.55 m，超预算失败 |
| `CBLDemoFusedContinuousProbe` | 融合档连续方向层：速度更快转向时方向权重跟上，关节步长不尖峰 |
| `CBLDemoFusedKeyboard8WayProbe` | 融合档 W→WA→W→WD：动画方向与速度方向夹角 < 0.22 rad，无片段重开 |

## 覆盖

| 类别 | 内容 |
|---|---|
| 数值 | 量子、误差预算、定点路径、黄金向量、静力接触均衡（异质法线/C>=4/力矩） |
| 状态 | 规范化状态、重锁、回滚、哈希 |
| 时间 | 物理率、提交率、tick 率矩阵 |
| 接触 | 预算、支撑帧、冲量、滑动、对等耦合 |
| 权威 | 仲裁规则、顺序独立 |
| 宿主 | 探针、扫掠、快照、端到端约束 |
| 动画接口 | `AnimGaitState`、1 tick 闩锁、脚滑比、MotionReport 桥接、Q0.15 方向原始值 |
| 协同契约 | `MotionQuery` / `MotionReport` / `MotionLedger` 布局与校验、报告闩锁、根残差裁剪与旋转、根运动/距离曲线两种位移来源、模式迟滞、传送/过期降级、高度请求夹紧、对账逐位确定性 |
| 输入/意图 | 内核 `MergeInputSnapshot`（死区/模长归一/量化一次完成）、`MotionIntent`；宿主去抖与相机参照系；对角线经 ±127 量化后仍为 45°，八向方向滑移门禁稳定 |
| 权威 | 参考实现每 tick 投 locomotion + brake 两个 `AuthorityGrant` 并跑 `Arbitrate`；急停保持段内 brake（High，VMax=0）胜出，W↔S 反向不投 brake；`--trace-mm` 输出 accepted/rejected/冲突位 |
| 清单 | 测试入口注册、套件清单守卫（`GtestSuites`）、定点黄金向量独立入口 |
| 动画运行时 | 57 维数据库、轨迹预测、InPlaceFacing、AABB/BruteForce、环境罚、RequiredTags、inertialization/过渡权重、脚锁、脚锚原语（渐入渐出/换脚/释放）、地面重基、显示层接地（探针回调/先埋后抬/禁用与缺探针）、根账本、checkpoint 回放、30/60 调度 |
| 融合位移 | 逐脚接地门控、材质 μ → 牵引预算、脚表面速度、脚锁残差与累计滑移比；八向逐向滑移/膝抖（`CBLDemoFusedDirectionProbe`） |
| 健壮性边界 | 快照头被写坏时按空段返回（不越界）、非有限输入不得进入被动通道、各向异性主轴表按元素数解释、脚滑标志互斥位 |
| 数据 | LDF 校验与二进制往返、.cblmm 数据库往返 |

## 验收

验收条款见 [CBL架构实现规范.md](../CBL架构实现规范.md) §18；数学适用域见 [kernel-math-audit.md](Research/kernel-math-audit.md)，本轮验证与残余风险见 [math-verification.md](Research/math-verification.md)；动画场景矩阵见 [animation-industry-bugs.md](Research/animation-industry-bugs.md)。证据来源：

- `ctest --output-on-failure`
- 黄金向量与状态哈希
- Demo 诊断输出：`--trace-mm`（代价/评估帧/脚锁相位/质量标记）、`--trace-coupling`（协同对账）、`--trace-timing`（分段耗时）、`--trace-ground`（接地读数）；融合档另有 `--trace-contact`（接触/牵引/滑移）

纯物理 Lab 的证据：[PhysicsLab.md](Testing/PhysicsLab.md)，含固定脚本、StateHash 和 headless 命令。

动画 Lab 的证据与人工验收清单：[AnimationLab.md](Testing/AnimationLab.md)。

## 门禁

| 门禁 | 命令 |
|---|---|
| MSVC | `Build\cbl.bat -Task all` |
| clang-cl | `Build\build-clang.bat` |
| 格式 | `Build\format-check.bat` |
| 源码模式 | `Build\lint-source-patterns.bat` |
