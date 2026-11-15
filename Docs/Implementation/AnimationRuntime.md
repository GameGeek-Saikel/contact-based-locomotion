# 动画运行时实现

Animation/ 是引擎无关的动画运行时。Demo 只负责把 glTF、Kernel 状态、支撑面与渲染接进来；运行时不识别 SDL、OpenGL、glm 或 Kernel 类型。

## 代码归属

| 路径 | 内容 |
|---|---|
| Animation/Math.h | Y-up 向量、四元数、TRS、平面、AABB |
| Animation/Types.h | MotionQuery / MotionReport / MotionLedger、57 维特征、配置与质量标记 |
| Animation/Skeleton.* | 关节层级、绑定姿势、足链、模拟骨 |
| Animation/Database.* | ClipData、MotionDatabase、DatabaseBuilder、AABB、.cblmm 读写 |
| Animation/Search.* | 特征提取、代价、环境罚、AABB/BruteForce |
| Animation/Pose.* | 姿态、PoseHistory、inertialization |
| Animation/FootAnchor.* | 单脚世界锚定原语：渐入/渐出、换脚交叉淡化、可选重锚、两骨 IK；站立 pivot 与双支撑副脚共用 |
| Animation/FootLock.* | 两骨解析 IK、Pending/Planted/Release/Swing |
| Animation/GroundRebase.* | 先埋后抬、逐脚抬升、二次迭代（支撑面来自查询） |
| Animation/FootGrounding.* | 显示层接地：逐点支撑探针（宿主回调）→ 接触闩锁 → 显示根重基 → 逐脚竖直 IK；引擎无关，Demo 只装接场景查询 |
| Animation/RootMotion.* | 根运动账本、distance matching 播放率 |
| Animation/Runtime.* | 30 Hz 搜索 / 60 Hz 姿态、过渡、降级、LOD |
| Animation/Trajectory.* | 宿主侧前向轨迹预测：限速积分 + 圆 vs AABB 截断/滑动 |
| Bridge/MotionCoupling.* | 内核 `MotionQuery` → `Anim::MotionQuery`；`Anim::MotionReport` → 内核 `MotionReport`；姿态修正写根骨；`Anim::MotionReport` → `AnimGaitState` |
| Demo/Animation/MotionAdapter.* | glTF 骨架/片段采样、最终姿态写回 |
| Test/Animation/ | 数据库、搜索、过渡、脚锁、重基、接地、运行时测试 |

## 坐标与空间

Anim 使用 Y-up、+Z 前、+X 右（glTF/Demo）。Kernel 使用 Z-up。转换只在 Demo 适配层：

- 位置：Kernel (X,Y,Z) → Demo (X,Z,Y)。
- 法线/方向：同一轴序。
- 脚锁的 IK 在 Anim 模型空间求解，但锚点存世界空间；每 tick 用当前 Position/Yaw 把世界锚点换算回模型空间。报告里的 Anchor 是模型空间，Bridge 再转回世界。
- 根偏移只写姿势，绝不写 CanonicalState。

## 数据库

ClipData 是采样后的片段（局部 TRS 数组）。DatabaseBuilder：

1. 按 60 Hz 重采样。
2. 自动判定真实根运动：只看根关节平移；否则用支撑相速度生成 Synthetic distance track。
3. 足接触标注：最低带 + 垂直速度 + 2 帧迟滞。
   原地片段的 authoring 速度用 **2 × 平均足水平峰峰位移 / 周期**（与 Demo 的步幅测速同口径）；支撑相逐样本速度会被 ball 骨滚动抬高，Sprint 实测 8.2 vs 步幅估计 3.66，因此不作为参考速度。
4. 计算 57 维特征：
   - 0–11 轨迹位置（0.2/0.4/0.6/0.8/1.0/1.2 s 局部 x,z）
   - 12–23 轨迹方向：角色**朝向**，不是位移方向；侧移/后退时两者不同
   - 24–35 双脚位置 + 速度（每脚 6 维）
   - 36–38 髋/模拟骨局部速度
   - 39–56 环境（六个时刻的椭圆中心 x/z + 身体高度）
   
   原地片段的 RootPosition 保持 0，脚特征直接是模型空间脚位置；不再把合成
   RootDelta 累加进 RootPosition 再让脚位置去减，否则 Walk 循环内脚特征会漂移 1.4 m。
5. 统计 Mean/StdDev（带按特征组的 stddev 下限，防止小样本放大噪声）。
6. 建 16/64 帧 AABB。
7. 输出 Coverage（片段、速度区间、支撑/摆动帧数）与构建警告。
8. 接触冲量预处理（v10，见下）。

### 接触冲量预处理（v10）

每个 @c FootPhase::Support 连续段是一条 @c ContactEvent；逐帧存 @c ContactFrame。两者都在构建期算好，运行时不从姿态反推：

| 量 | 定义 |
|---|---|
| 接触点 | 鞋底球部/跟部里**模型空间 Y 更低**的一个（脚掌滚动时切换） |
| @c ContactFrame::FootVelocityLocal | 接触点**材料点**速度 = 踝线速度 + ω×r；含脚掌转动 |
| @c ContactFrame::BodyVelocityLocal | **踝/腿根线速度**；身体平移基准，不是 @c -FootVelocityLocal |
| @c ImpulsePerKilogramLocal | 踝线速度 - 动画根速度；补腿根相对身体的平移差 |
| @c WindupScale | 本次接触已过帧数 / 总帧数；按**实际动画接触时间**归一化 |
| @c ContactEvent::BodyVelocityLocal | 整段接触的**动画根速度平均**，身体推进基准 |
| @c ContactEvent::ImpulsePerKilogram | 整段前馈冲量模长，用于诊断/标定 |

Jog 实测：趾/跟材料点约 6.9 m/s、踝线速度约 3.5 m/s、根速度 2.81 m/s。三者不能混用；把趾点速度当身体速度会把身体推快。

构建期限制首末帧滚动尖峰：单帧材料点速度超过本次接触中位速度 2 倍时按比例收住。样本按 (片段, 足, 片段内帧) 排序，@c MotionDatabase::FindContactFrame / @c FindContactEvent 二分/区间查表；@c ContactFrame::WindupScale 与 @c ContactSeconds 随 .cblmm v10 序列化。

运行时 Run/Jog 非侧移的支撑速度已改读 @c ContactEvent 的平均根速度；Walk/侧移、转向与逐肢体冲量求解仍走旧的 @c MotionFrame::Feet[] 路径。@c ContactFrame 已具备“无滑移目标 + 实际接触时间前摇”的数据契约。原型（接触目标 + 漂移反馈）在八向平地实测锚点误差均值 0.1–2.8 cm，但 A/D 与奔跑侧向的推腿方向/速度匹配仍不稳定，回退为数据层先行。

.cblmm 是小端二进制：magic/version/帧率/骨架/片段/帧/归一化/权重/覆盖率。当前版本 10：接触冲量预处理（v10）。v2/v3 旧文件不兼容。Load 时重建搜索索引；损坏文件返回 false，由 Demo 回落 legacy。当前没有写入内容校验和，版本/长度/有限值校验仍保留。UAL1_RM/UAL2_RM 的 Jog 根速度与原地步幅不一致；`--rm` 下由 Lab 把 Jog 帧速度改写为 2.8/0 并改走输入积分（见“根运动提取”）。Sprint 不再加载。

## 搜索

- BruteForce 与 AABB 两种模式；测试保证两者选到同一帧、代价一致。
- 帧索引升序遍历，同代价取最小索引。
- 候选过滤：one-shot 末尾窗口、按模式必选/排除标签、turn 只允许前 3 帧作为起点。
- 当前帧在普通搜索中始终是候选；同一片段且与当前帧相距不到 IgnoreSurroundingFrames 时不做“同位置切换”，让播放自然走过去。
- 改进阈值默认 0.90；动画 Lab 使用 0.82、冷却 21 tick（覆盖 350 ms 过渡）、搜索 10 Hz。
- 显式方向项 DirectionWeight：比较候选根位移方向与查询末段（1.2 s）轨迹方向。没有它，纯侧移会退化到斜向片段；默认只启用 body-forward 的 cardinal Walk，对角变体因 body yaw 约定不一致默认排除。
- 奔跑手动解析 `Run_*` / UAL `Jog_*`：Run 优先，UAL 没有 Run 时使用 8 个 Jog 循环；Jog 起止不存在，因此是循环 + 加速斜坡。Sprint 动画已从 Lab 的数据库/播放路径移除，源 GLB 保留但不加载。Run 的 Loop 段不锁单片段，8 个方向循环都参与搜索；连续 Run 层用同一组 8 个 loop 做 Catmull-Rom 混合。
- 奔跑候选由宿主显式给出：`MotionQuery::RequiredClipTags` / `ExcludedClipTags` / `MaxCandidateFrameOffset` 覆盖运行时的 Walk 规则；Loop 段要求 `Run|Loop` 或 `Jog|Loop` 且不锁单片段，Run/Jog one-shot 用 `RunEnter`/`RunExit` + `LockSelection`（候选窗口前 2 帧）。`MotionQueryFlagRun` 标记当前查询属于 Run 连续层，回 Walk/Idle 后立即撤销；`MotionQueryFlagLockSelection` 只用于 one-shot。运行时不再内置 Sprint 阶段标志，Walk 查询仍用 `MotionQueryFlagLocomotion`。
- 查询姿态使用**原始目标片段姿态**（QueryPose/QueryHistory），不读 foot lock/rebase 后的 FinalPose；否则脚锁把脚速度改成 0，搜索据此换帧，形成“锁脚→换帧→再锁脚”的反馈。
- 环境代价：候选未来位置到 EnvironmentProxy 的 2D 椭圆距离 + 垂直范围重叠。动画 Lab 默认平地时 EnvironmentCount=0；`--scene full` 会从静态盒体填充代理。`RuntimeConfig::EnableEnvironment=false` 会同步到 `SearchConfig` 并跳过该代价。
- 查询数据由宿主按需构建：`MotionRuntime::MaySearchThisTick` 模拟本 tick 的连续层/过渡/冷却/搜索周期门控，返回 false 时保证 `Tick` 不会搜索。动画 Lab 据此跳过环境代理与轨迹预测，只在可能搜索、10 Hz 刷新或转身时构建；返回 true 只是保守可能，转向/选择锁的跳过仍由 `Tick` 决定。
- 长时程是 **bounded recursive beam rollout**：先保留 top-K 候选，再沿外推未来查询做多段贪心搜索，按 `LongHorizonDiscount` 累计未来代价；另保留从最后两段外推的 1.4/1.6/1.8 s 候选 root-delta 轨迹项。`LongHorizonDepth/Beam` 可调。

### 搜索的热路径约束

搜索是动画层唯一按帧数线性增长的开销，下面的写法都是为了把它压在预算内：

| 项 | 做法 | 原因 |
|---|---|---|
| 归一化系数 | 每次 `Search` 只建一次 `FeatureScales`（权重、标准差、有效维下标表） | 逐帧重算 `std::max(FeatureStdDevFloor, StdDev)` 是 57 次分支 + 查表 |
| 当前帧代价 | 只算一次 | 旧实现为 `std::isfinite` 与赋值各算一次 |
| 候选过滤上下文 | 当前帧所属片段与帧数提到循环外 | 每个候选都要 `GetFrame(CurrentFrame)` 两次查表 |
| 盒下界 | 16 帧盒按 `FirstFrame / 16` 直接得到下标区间 | 旧写法对每个 64 帧盒线性扫全部小盒，真实库每次搜索上万次空转 |
| 剪枝余量 | 下界减去 `max(0, TurnMatchBonus)` 再比较 | 转向候选有负偏置，不减余量会误剪掉整块转向片段 |
| 长时程窗口和 | 每片段 root 位移前缀和，O(1) 取窗口 | 旧实现每帧重算 84+96+108 次 Vec3 加法 |
| rollout | 复用同一套 AABB 遍历与剪枝，并按 (horizon, 当前片段) 记忆化 | 旧实现是 beam × depth 次全库暴力扫描（8×3×3621 ≈ 9.2 万次/搜索） |

rollout 的记忆化是精确的：前瞻结果只取决于 `(horizon, 当前帧所属片段)`——候选过滤只看当前片段与
其帧数，不看当前帧本身——因此同片段候选可以直接复用。剪枝同样精确：被剪掉的盒的下界严格劣于
当前最优，取值与同代价 tie-break 不变。

### 每 tick 的固定成本

- `MotionRuntime::Initialize` 只在加载时验证一次 `MotionDatabase::IsValid()`。该检查遍历全部
  3621 帧的 57 维特征；旧实现每个 `Tick` 都重跑，真实 UAL 库上约 0.10 ms/tick，占运行时
  固定成本的大部分。`Tick` 现在只读 `DatabaseValid` 缓存。
- 连续方向层需要 4 个方向姿态，但只用它们的局部 TRS。`SampleFrame(..., false)` 跳过这 4 次
  全骨架 `ComputeGlobals`，混合结果统一求一次；主帧在连续分支里也不再先求一遍全局。
- 实测（UAL 库，3621 帧）：`MotionRuntime::Tick` 约 0.21 ms → 0.03 ms；动画 Lab headless
  单 tick 约 0.13 ms → 0.03 ms；`CBLAnimationBench` 大库单 tick 136–180 µs → 39 µs。

## 姿态管线

每个物理步：

1. 采样 DB 帧（线性 + 最短弧 Slerp）。
2. 保存原始目标姿态 QueryPose/QueryHistory，供下一次搜索读取（不含 IK/重基）。
3. 过渡有两种实现，由 `RuntimeConfig::UseInertialization` 选择：
   - **crossfade（默认）**：旧片段（source）和新片段（target）都继续按各自速度播放，按 smoothstep 权重混合 pose；
   - **inertialization（Lab 开启）**：target 从切换瞬间起全速播放，把切换瞬间的显示姿态差作为偏移叠加并衰减；旧 pose 取上一 tick 的 `FinalPose`（含未结束偏移），连续切换不会跳变。普通移动 350 ms、涉及 Turn 片段 200 ms、Idle→Walk 起步 180 ms。
4. PoseHistory 保存最终局部姿态（8 帧）。
5. 根运动账本（Blended 用低通到单帧残差，不累加；Coupled 只写请求）。
6. 地面重基（仅动画接触相脚；先埋后抬、二次穿透修正）。
7. 脚锁（世界锚点、平台速度、释放条件、两骨 IK；只锁水平，垂直保留动画踝高）。
8. 一次全局求值；Demo 把 local pose 写回 AnimationPlayer，渲染/探针/形状读同一份。

## 根运动提取

`RuntimeConfig::EnableRootMotionExtraction` 默认关闭。开启后，`MotionRuntime::SampleFrame` 对 `RootPolicy::Extract` 片段在插值前逐帧剥离水平 root 位移（X/Z），输出姿势回到模型原点；`MotionReport::RootDelta` 保留同一 tick 的世界位移，由宿主消费。垂直位移不剥离，留给地面吸附；非 Turn 片段的 root yaw 仍不消费。

Animation Lab 的 `--rm` 打开该开关，并把 `StepMovement` 切到 `RootMotionDriven`：不再按输入速度积分位置，而是把 `Report.RootDelta` 加到角色位置后重做水平碰撞与地面吸附。

报告同时给出 `DistanceDelta`（距离曲线本 tick 推进量）与质量标记 `RootMotionExtracted`：
原地片段的根位移为 0，协同层用距离曲线对账（只含水平），提取根运动的片段用根位移对账。
两者的选择在桥接层折成契约的 `MotionReport::DeltaSource`。
根骨偏航以**绑定姿势**的根骨前向为基准（`Anim::RootBoneYawOffset`）：UAL 一类资产的绑定根骨
朝 -Z，直接对模型 +Z 取夹角会得到恒定的 π，50° 判定永远为真。基准来自资产而不是硬编码轴，
因此换骨架不需要改判定。


奔跑是例外：UAL RM 的 Sprint 根速度约 8.25 m/s，但 Sprint 已不加载；Jog 的 RM 根速度与原地步幅也不一致。`--rm` 下 Lab 在数据库交给运行时之前把 Run/Jog 循环速度改写为 2.8（one-shot 为 0），并在 Run 阶段改回输入积分；姿势仍剥离水平根位移，Walk/Turn 继续消费 RM。

### Animation Lab 移动转向

移动输入存在时 Lab 不播 turn-in-place；身体朝向跟随控制帧，速率按朝向误差分两档（`LabMoveConfig::MovingTurnRateRadPerSec` 2.5 rad/s → `FastMovingTurnRateRadPerSec` 6.0 rad/s，20°–60° 之间 smoothstep）。速度不再按角速度旋转，而是直接向 wish 向量加减速：W→S 在输入当 tick 就请求新方向，接触脚先刹旧动量再推新方向并切 `Walk_Bwd`；W→A/D 直接侧移（`Walk_L/R`），身体不跟着速度方向转身。相机 180° 反转时 W 的 wish 仍是控制帧前方，速度不会反向；只有真的按 S 才进入 Bwd。

相机本体可以比角色转得快得多（鼠标甩动实测可达 1000°/s 以上）。Lab 因此把 WASD/朝向的参考系做成**控制帧**：`LabMoveState::ControlYaw` Walk 按误差分档（2.5 → 6.0 rad/s）、Run 用 4–9 rad/s 的半径档、站立 8 rad/s 跟随原始视角；移动、朝向、查询方向特征全部用控制帧。这样相机甩到角色正面时，原始视角与身体的夹角仍可到 180°（`bv`），W 的 wish 仍是控制帧前方，不会把 Walk_Bwd 触发出来；S/A/D 则按输入方向直接切 Bwd/L/R。

Run 的速度方向不再用固定角速度：`EvaluateRunTurnRate` 以目标转弯半径反算角速度（`ω = speed / 0.35`，钳到 4–9 rad/s），但融合档再按接触预算**限速**：
`LegTurnRateLimit = min(TurnDirectionTractionMps2 / v, v / MinTurnRadiusMeters)`（默认 3.5、
0.60 m → 5.5 m/s 下 0.64 rad/s、1.07 m/s 下 1.78 rad/s），控制帧、身体与 8 向方向层共用
这条上限。旧实现身体用 `a_turn·lead/v`（`TurnRateLeadScale=0.48`）另加 1.0 rad/s 下限，
5.5 m/s 下比接触预算快 57%，速度方向永远追不上，承重脚被横拖 1.2 m/s。

**冲刺大角度切向（WA→D / WA→A）**：动画与制动分开处理。显示姿态在输入变化的当帧按
**意图**直切（连续方向层 `SnapAngleRadians` 直切 + inertialization，不跟身体动量慢慢
扫）；制动照旧发生：90°–135° 走 `SprintTurnBrake`（`SprintTurnBrakeCosine` 0.50，
0.30 s 零请求保持），只有 >143° 才算反向（`ReverseBrakeCosine` -0.80——旧值 -0.2
把 135° 误判成反向，只走 0.10 s 且不置 `BrakeWalk`，制动窗口里几乎没有接触冲量，
玩家看到的是“完全没有制动效果、脚在滑”）。制动段置 `Sprint.BrakeWalk`：查询用
`RequiredClipTags = Walk` 强制切 Walk（Jog 支撑占空比 ~14% vs Walk 55–70%），踩地的
支撑相吃掉旧动量；同时查询的方向仍取输入意图（`DesiredVelocity` 在制动段被清 0，
方向层改读 `MotionIntent` 的方向），所以 Shift+D 的腿部发力从第一帧就在——腿部制动
与腿部发力叠加。大角度输入切向还会立即置零方向搜索冷却并 `RequestSearch`。冲刺状态机
在快速转向把速度压到 Walk 档以下时有 ≤0.8 s 的免退 Run 宽限（只对 <143° 的切向），
避免转体中途闪 Walk/换片段。实测 `--run-steer` 的 wa_to_d：Walk 片段 0 → **18 tick**
（制动段）、切换 0 → **1**、驱动脚滑移 5.70 → **4.50 m/s**（p95 5.52 → 4.25）、最低速
0.33 → 0.37。残余滑移来自 5 m/s 下 Walk 播放率被距离匹配放大到 4×：动画脚速 2.3 m/s
仍低于身体 5 m/s，0.30 s 制动窗口内先滑后停；继续压低需要在制动段播静态踩地的 Stop
片段（`ExitClip`），而不是 Walk 的步幅。

**冲刺中的键位换向也走 Lean 快速转向**：Shift+W 时按 A/D（W→WA/WD），斜向片段的
target 速度低于前跑、接触预算下要 1.8 s 才转过去，支撑脚在这段时间被横拖（stride 与
velocity 夹角 0.78 rad、p95 滑移 0.42）。状态意图 `Steering.FastTurn` 对“冲刺 + 前向输入 +
行进方向差 > 0.12 rad”同样返回真：内核把速度按它转向、方向层按同一档追步幅、
Lean 权重加一项“状态意图与速度夹角 / 0.35 s × 速度 ÷ a_turn”。实测 W→WA：转向
1.8 s → 0.23 s、stride 夹角 0.78 → 0.15 rad、p95 滑移 0.42 → 0.16 m/s、Lean 0.62；
W+A 与 W+D 的 Lean 方向分别取状态意图差角的符号（+1/−1），不会都用同一个片段。
支撑脚 pivot 仍只服务“身体绕脚在转”的相机转向，键位换向不锚脚（否则钉住再弹回）。

**奔跑的相机转向不降速**：5.5 m/s 下接触预算只允许 0.64 rad/s（8.6 m 半径），而
90°/0.6 s 需要 14 m/s² 横向加速度——12–14% 的支撑占空比给不出。相机转向期间改走
**Lean 前导**：控制帧/身体/方向层按 `RunCameraTurnRateRadPerSec`（2.5 rad/s）拧向视角，
内核把水平速度按身体朝向同步旋转（保持速度大小、每 tick 同一转速上限），由
`Jog_Fwd_LeanL/R` 的倾角承接观感，支撑脚 pivot 按住承重脚。只对“用户主动转视角”
（`|ViewYawRate| > 0.4` 或视角差角 > 0.20 rad）生效；键位换向与走路仍按接触预算与
最小半径。实测奔跑相机转向：速度 5.40–5.51 m/s、播放率 1.00、支撑脚横向速度
0.06–0.12 m/s、驱动脚滑移 P95 0.14–0.22 m/s。
控制帧冻结是“相机比角色转得还快”时的**检查模式**，默认关闭：相机只要在动，角色就连续转向——甩视角当帧起步（`startTicks=0`），没有“先顿一下再转”的死时间。`--camera-freeze` 打开冻结后，单 tick 角速度超过 `ControlFreezeRateRadPerSec`（由 `MakeMoveConfig` 取快速档 × 1.2，默认 7.2 rad/s）才冻结 0.15 s，角色保持当前走向、相机只负责观察；停手后控制帧再按分档追上视角。`--camera-spin-probe`（W + 10 rad/s 转 0.5 s，高于快速档 6 rad/s）同时跑 Walk/Run 与连续/冻结四种组合：默认连续跟转要求起步 ≤ 2 tick、平均角速度 > 3 rad/s、停手 1.5 s 内与最终视角差 < 0.35 rad、连续层激活且无 `Bwd`；Run 额外要求身体/速度夹角 < 0.60 rad、前进 > 0.80 m；`--camera-freeze` 模式要求 spin 段 body 漂移 < 0.30 rad 并同样收敛。

同样的转向能力必须进入 Motion Matching 查询：轨迹从**当前速度**出发，按 `AccelerationMps2`/`DecelerationMps2` 预测 0.2–1.2 s 的可达位置，而不是直接外推相机相对的 `DesiredVelocity`（启用 velocity steering 时转向速率取同一分档；Lab 默认关闭 steering，速度直接向 wish 加减速）。否则移动中把视角甩到角色正面时，输入意图瞬间反 180°、身体/速度还在原方向，查询轨迹整条向后，搜索会选 `Walk_Bwd`（前进/侧移却播倒退步态），并随 10 Hz 搜索反复换片段，表现为向后摔倒般的倾斜抖动。静止起步时控制器直接在 wish 方向加速，预测起点也用 wish；松开输入时沿当前速度滑行减速，不把方向拉回世界轴。

预测器在 `Animation/Trajectory.*`：W/A/S/D 直接换向的目标方向固定，速度方向按 `PredictionTurnRateRadPerSec`（2.5 rad/s）从当前速度收敛到 wish；当前速度已对齐时仍是直线，但不会再在第一个子步瞬时折 90°（`MaxCurveAngleRadians=0`、`DesiredYawRateRadPerSec=0`）。只有“按住方向 + 转视角”时是**目标驱动曲线**：目标方向取**状态意图** `Movement.Steering`（移动层已把输入解析成视角坐标系下的世界方向；按住 W 就是视角方向，按住 A 就是相对视角向左；不是限速后的控制帧——控制帧只是中间量，慢速对视角时可能落后 1 rad 以上），速度方向从当前方向按可达转速收敛，**到达后沿瞄准方向直行**。这样“视角转 45° 后停手”的预测是短弧后直线，而不是把当前转速外推到 1.2 s 画成一个圈。可达转速 = max(速度方向实际转速（0.20 s 低通）、身体领先差角 × `PredictionLeadRatePerRadian`（2/s）、Walk/低速大角度时的身体转速)，按 `PredictionTurnRate` 限幅。`--prediction-track-probe`（转视角后停手）：walk 0.01 m、walk 4 rad/s 快甩 0.01 m、run 转视角 0.03 m、急甩 0.21 m。`MaxCurveAngleRadians` 的 O3DE 位置曲线仍保留给显式开启的调用方（与当前方向 > 120° 时保持直线，S 后撤不绕半圆）。固定子步积分 0.2–1.2 s；0.2 s 前的实际积分点写入 `TrajectoryPredictionResult::LeadIn*`，只用于调试绘制：它们每 25 ms 一个，只连成线、不画箭头/十字，标记只落在等间隔的 0.2–1.2 s 查询采样上，否则高速 Run 会在脚边堆出一团预测点；再用与移动壳同一条**圆 vs AABB / 陡峭三角形墙**规则做 collide-and-slide。坡体在 `SceneCollision` 里除顶面外还登记两张竖直侧墙三角形（`AddRampCollision`）；移动壳按与角色位置对应的**局部顶缘高度**判定，低侧缘当台阶、高侧缘才按二维圆推出，因此能从坡脚低侧缘走上坡体，而不会从高侧穿进渲染的坡面。可行走坡顶仍交给 `StickToGround`。宿主提供 `TrajectoryGroundProbe`（向下 trace 场景）后，可行走坡让脚底与采样点跟坡面抬升，陡于 `MaxWalkableSlopeCos` 的上坡只保留沿坡缘分量；移动壳与预测器都在运动方向 `RadiusMeters` 处做前缘探针，陡坡前提前停，避免胶囊前半插进坡面。`SurfaceHitKind` 把三角面顶面和盒体顶面分开：前缘遇到**三角面**且高度差 > `StepHeightMeters` 时按墙整步退回（坡体侧面），盒体顶面仍交给 AABB，避免把沿墙滑动误判成撞墙。迎面被墙、0.45 m 台阶或 50° 斜坡挡死（自由距离减实际距离 > 0.2 m、末速 < 0.3 m/s）时，宿主把查询改走 Idle-only，角色不再原地踏步；斜向撞墙则沿墙滑动并保持 Walk。移动壳另有实际位移兜底：只有 `ResolveHorizontalCollisions` 本 tick 真的发生碰撞时，连续 0.10 s 实际水平位移低于指令 25% 才置 `Blocked`；平地换向的动量投影不再触发。融合档内核不走场景水平解算，不产生这种 `Blocked`，墙前减速由 `headOnBlocked` 负责。动画 Lab 的 `--prediction-probe` 覆盖开阔地 1.2 s 可视距离、墙面零穿透、贴墙滑动、低台阶忽略、50°/12° 斜坡与 W→A 转向曲线；`--terrain-probe` 额外覆盖低侧缘进入、只含三角形墙的 `Blocked + Idle` 路径。

实测（47 s 录制：W 按住 + 鼠标 1000°/s 甩动 + W/D 点按）：旧逻辑 295 帧 `Walk_Bwd`、`maxWishBody=177.5°`、11 次换片段；控制帧修复后同一份输入 0 帧 `Walk_Bwd`、`maxWishBody=90°`，只剩 `Walk_Fwd`（以及松开按键时的 1 帧 `Turn90`）。

移动中的查询还带 `MotionQueryFlagLocomotion`：`RequiredTags` 限定 `Walk`，当前片段不是 Walk 时强制切换，已经是 Walk 时仍走 18% 改进阈值（`SearchConfig::ForceSwitchWhenTagsMissing`）。4 cardinal 数据库下对角输入（W+A/W+D = 45°）没有精确匹配的片段，Idle 的零位移特征有时比最近的 Walk 更便宜，旧逻辑会把搜索钉在 Idle（脚下滑行）；该 flag 把候选限制到 Walk 后对角输入会切到最近的 cardinal。方向门限也从 45° 降到 30°：对角/快速转向时主动 `RequestSearch`，不再等 18% 阈值。

`--turn-move-probe` 验证甩视角后起步 ≤ 2 tick（无死时间）、`maxYawRate ≤ 快速档 + 0.2`、153° 响应 ≤ 54 tick、`body-velocity < 0.60 rad`、上身先导 > 0.10 rad、步频加成 > 1.05、`nonForward=0`（连续层未激活时）、`turnMoving=0`。`--reverse-probe` 覆盖 W/A/D/W+A/W+D 的瞬转 180°、每 0.5 s 甩相机与连续绕转，除 S（真后退）外不得出现 `Walk_Bwd*`。`--spin` 诊断显式关闭 steering，保留原始的急停急转几何压力。

快速转向的动画侧有三层补偿，都在 Lab 侧、不改运行时搜索：`MotionQuery.TimeScale` 按 `|YawRate|` 把播放速率最多提到 1.25×（转身时支撑相更短，脚被身体拖着扫过的距离更小；RM 路径不调，因为根位移会一起变快）；`StepFacing` 在移动转身时把 spine/neck/head 朝视角方向先导最多 15°（`MovingTurnUpperBodyLeadRad`，带 0.05 rad 死区），身体跟上后自然收回；站立大角度转身等待 Turn 片段搜索的几帧里也用同一先导，避免全身定住（`--turn-probe` 打印 `startTick` / `upperStart`）；方向过渡仍由 8 向连续层与 inertialization 负责。实测 180° 甩视角：单一 2.5 rad/s 需 64 tick（1.07 s）转到 153°，默认分档 28 tick（0.47 s）且第 0 tick 起步（无死时间），`bodyVelAngle` 0.34、关节步长 0.087 m、连续层 270/270 帧激活。快速档超过 8 rad/s 时速度的加速度跟不上身体角速度，bodyVelAngle 会超过 0.60 门禁，因此默认停在 6.0。

停步：距离匹配播放率 = `bodySpeed / 片段标定速度`，`DistanceMatchingConfig::MinScale=0.2`。松键后 Walk/Jog 的播放率随身体速度线性下降，**不再在 0.75 m/s 就切 Idle**（那会让身体还在动、动画已经站着）；速度 <0.20 m/s 时才撤销 locomotion 限制、`CancelTransition()` 并请求 Idle-only 搜索。实测 Idle 9 tick 接上、Walk 最低约 0.45×，最后约 0.2 s 的减速交给过渡。`--stop-probe` 门禁：`idleTick ≤ 12`、关节步长 <0.12 m、不出现 `Walk_Bwd`；播放率不再设固定 0.55× 下限。

过渡质量：`--transition-probe` 交替 W/A/D，比较稳态行走与过渡期踝/膝速度。旧 200 ms crossfade 的踝速度是稳态的 2.01×；200 ms inertialization 1.86×；350 ms inertialization + 直接 cardinal 切换降到 **1.12×**（300 ms 时 1.25×，300 ms crossfade 1.29×），过渡步长 0.041 m（稳态 0.037）。Turn 片段保留 200 ms，避免慢速转身在片段结束前没送到目标角。Lab 可用 `--crossfade` 回退做 A/B。`--transition-probe` 门禁：过渡踝速度 ≤ 稳态 1.20×、过渡关节步长 < 0.06 m。

前后/左右：`StepMovement` 不再把速度方向按 2.5 rad/s 旋转（满速 W→S 会扫半径 0.48 m 的半圆），而是直接向 wish 向量加减速。反向输入先进入零请求保持段（走路 0.10 s、奔跑 0.30 s），保持段内**请求速度为 0**、查询速度仍跟新 wish（动画提前转过去）；保持段结束后接触脚用 μ·N 先刹旧动量再推新方向；W→A/D 直接侧移。**保持段按动量续期**：奔跑 5.5 m/s 时固定的 0.30 s 只够刹掉约 2 m/s，保持段一结束新方向推进就与旧动量对消，剩下的动量在 Jog 腾空相里只能靠惯性滑（实测 3.5 m）。现在只要速度仍 >1.5 m/s 且旧速度与新 wish 夹角 >120°，保持段逐 tick 续期到速度进入步行档。保持段内临时播 Walk 以获得接触脚（支撑相占空比 55–70%，Jog 只有 12–14%），并在保持段首个 tick 取消过渡、立即搜索。身体保持朝控制帧，动画按相对方向切 Fwd/Bwd/L/R，方向过渡固定 1×。纯 S 时宿主把候选锁到 `Walk/Jog | Loop | Backward` 并排除 `Bwd_L/Bwd_R`，搜索直接选 cardinal Bwd，避免先过渡到斜向再二次切 Bwd。`--fore-aft-probe` 实测 W→S：body 漂移 0.000 rad、横向 0.00 m、后退 1.79 m、`Walk_Bwd_Loop`，过渡播放率 1.000、接触脚反向发力=1；W→A：body 漂移 0.000 rad、左移 1.64 m、`Walk_L_Loop`。

连续方向混合：`RuntimeConfig::LocomotionBlend` / `RunLocomotionBlend`（`LocomotionBlendConfig`）可在 Walk 或 Run/Jog 状态下用 8 个方向循环做无级混合。配置由宿主在数据库构建后填入 8 个 `ClipIndices` 和对应局部方向；**八向片段的落脚步相位由宿主在 DB 构建后归一化**（`NormalizeLocomotionPhase`：按第一只脚的支撑相起点对原地循环做帧的循环旋转）。UAL 的 Walk 八向片段本来就同步（落脚步都在相位 0），但 Jog 的后退三条比前进晚 ~0.32 周期——不归一化时同一个归一化相位下混合姿态的脚位错开 1/3 周期（实测单帧关节步长 0.11 m、反向制动让步幅权威拿到错位脚速）。归一化后侧移冲刺的驱动脚滑移均值 0.61 → 0.28 m/s、峰值 2.38 → 1.21 m/s，`--key-brake`/`--side-drive`/`--enter` 全部保持通过。旋转只作用于 `RootMotionPolicy::InPlace` 的循环，避免根位移片段在循环接缝跳变；运行时用当前 Walk 片段的归一化相位采样全部 8 段，按 `MotionQuery.Velocity`（或轨迹第一采样）相对 `Yaw` 的局部角度取相邻两段，并用**4 个相邻片段的周期性 Catmull-Rom** 插值。段两端的切线都由 `(next - previous) / 2` 给出，因此 45° 锚点处位置与速度都连续（C1），360° 换向没有接缝；两段线性会在锚点折角，smoothstep 端点斜率为 0 会“停一下”，正是键盘 WA→W→WD 卡顿的两个来源。混合方向以 `MaxDirectionRateRadPerSec` 跟随输入；运行时默认 3 rad/s，方向差超过 15° 的部分按 `DirectionRateGain` 加速，封顶 `MaxDirectionRateLimitRadPerSec`。Lab 覆盖为 4.5 rad/s、gain 0、封顶 10 rad/s，让方向层紧跟加速度限速后的速度方向，同时把键盘换向的关节步长压在 0.12 m 内（实测最大方向夹角 0.185 rad、步长 0.071 m），而不是在速度方向之后再串一个慢低通。速度过零（W↔S、A↔D 反向）时保留上一混合方向，不再重置/交给搜索，主片段保持 Walk；Lab 的 A/D、W/S 对按还以最后按下的键为准。大角度跳变不再开 inertialization；Inertialization 只负责 Idle/Walk/停步/转向这些状态切换。当前片段只保留状态、脚相与根 delta 主参考。连续 Walk 时跳过 Walk→Walk 搜索，停步/转向查询仍照常；脚锁在连续层激活时跳过（当前实现只锁主片段，和混合脚不一致）。Lab 默认 `EnableDiagonalClips=true`，搜索主片段可以是原生对角；8 个原生片段由 `--native-8-probe` 验证（8/8 命中）。`--no-diagonal` 回退 4 cardinal 搜索，`--no-continuous` 回退纯原生 8 向。`--continuous-probe`（24 个 15° 角度 + WD→WA 90° + W→S 135°）实测方向误差 0.003、Walk/混合占比 1.000、关节步长 0.122 m（换向帧的播放率放大，纯动画子集门禁 0.13 m），作为 CTest；`--keyboard-8way-probe` 覆盖 W→WA→W→WD，要求连续层全程激活、无过渡重开、方向夹角 < 0.22 rad；`AnimationRuntime.ContinuousDirectionBlendIsC1AtAnchors` 用非均匀标记值直接验证 45° 锚点平移与旋转的左右导数连续且非零。

起步：Idle 阶段 10 Hz 搜索也可能正在进行 Idle→Idle 帧切换（`BlendActive=true`），按 W 后搜索被 `!BlendActive` 挡住，角色先加速、动画还停在 Idle。Lab 在移动输入的上升沿 `CancelTransition()` 并立即搜索，起步 Idle→Walk 过渡固定 180 ms。实测 Walk 在按下后的第 0 tick 选中，选中前位移 0.001–0.002 m（旧逻辑 0.13 m）；剩余 0.18 s 的偏移衰减把脚带到新相位，起步种植脚速度约 0.88–0.92 m/s。`--start-probe` 门禁：walkTick ≤ 2、preWalk < 0.05 m、种植脚 < 1.2 m/s、关节步长 < 0.10 m；融合档额外要求首次 Stance 前 `preStance < 0.02 m`、`AppliedAccelMps2 < 0.05`（`CBLDemoFusedStartProbe`）。

UAL retarget 的 root 恒定 -90° X，pelvis net pitch 会让 Walk/Turn 整身倾斜。DB 构建前在内存中对 Idle/Walk/Turn 的 pelvis 做直立校准，不改源 GLB；root 不动，避免破坏 root motion/朝向特征。


### Animation Lab 站立 Turn 单脚 pivot

### 移动转向的 Turn-in-Place（Lean 混合）

`LocomotionBlendConfig.LeanClipIndices` 存一对与 8 向跑步同周期的 Lean 循环
（`Jog_Fwd_LeanL/R_Loop`，数据库里带 `LeanLeft`/`LeanRight` 标签，宿主用
`Search.ExcludedTags` 把它们挡在常规搜索之外）。`MotionQuery.TurnInPlaceWeight` 与
`TurnInPlaceDirection` 由宿主给请求，运行时按 0.08 s 响应平滑；左右换向时先把权重
压回 0 再换片段，避免同一相位交叉淡化出“两侧同时倾斜”的中间姿态。宿主的权重取
“身体偏航速率”与“转向需求”（镜头角速度/视角差角 × 速度 ÷ 腿部横向牵引）的较大
者：大速度下身体角速度被牵引限住，需求项让 Lean 先于身体转过去出现。相机转向不再
为了“转得过去”把奔跑速度压到走路档（那会让权重条件 `> 1.80 m/s` 失效、Lean 与
pivot 双双退出），转速由 `TurnDirectionTractionMps2/v` 限制。权重非零时，
`BuildContinuousLocomotionPose` 在主片段归一化相位映射出的 Lean 相位上采样 Lean
片段，逐关节 lerp/slerp 混进 8 向姿态（只对 Run 混合生效）。`MotionReport` 回写
平滑后的权重与方向，探针据此判定 Lean 是否真的生效。

只用 WASD 换向时身体偏航速率≈0，请求权重为 0，8 向步态独立覆盖方向变化；
`--camera-turn-probe` 覆盖两种相机转速下的闭环。

### 连续方向层的开/关与直切阈值

连续方向层（8 向混合）开或关会整体换掉 WorkingPose。如果那一 tick 没有发生片段
切换，运行时（inertialization 路径）会从上一帧最终姿态起一次过渡，避免 8 向混合
↔ 主片段在一帧内硬切；第一 tick 没有历史姿态时直接按连续层首帧生效。crossfade
路径不做这件事：它的 source 是主片段本身，起过渡会把混合拉回主片段，破坏连续层
的 C1 性质（`ContinuousDirectionBlendIsC1AtAnchors` 覆盖）。

`LocomotionBlendConfig.SnapAngleRadians` 从 90° 提到 110°：90° 的移动键换向
（W+A→W+D）改为按速率扫过去，只有明显反向（A↔D、W↔S）才直切，避免扫过整个 8 向
周期。

### 方向速率上限（零脚滑）

`MotionQuery.DirectionRateOverrideRadPerSec` 非零时，方向层按它扫向目标方向，
不再用配置的固定速率。Animation Lab 在奔跑中填 `a_turn / v`（`TurnDirectionTractionMps2`
/ 当前速度，0.5–6.5 rad/s）：速度越高方向转得越慢，支撑脚的步幅方向才跟得上身体
速度，脚不会在转向时横向拖。走路的支撑相占空比高、身体跟得上 45° 键位跳变，不填
这个上限。

Animation Lab 的方向层速率 = `TurnDirectionTractionMps2 / 当前速度`，默认 3.5（≈ 跑步
支撑相能提供的峰值横向加速度）：5 m/s 下 0.7 rad/s，90° 约 2.2 s。这是物理上限——
想更快只能刹车降速。相机转向时控制帧、身体与方向层共用同一条上限；旧实现身体用
`a_turn·lead/v` 另加 1.0 rad/s 下限（5.5 m/s 下是 1.0，比接触预算快 57%），速度方向
永远追不上，承重脚被横拖 1.2 m/s。

支撑脚步幅的低通从 0.05 s 收到 0.012 s：转向时步幅方向变化尽快写进请求速度，身体
不再比动画慢半拍（转向脚滑 p95 0.61–1.69 → 0.38–0.96 m/s）；再短会把换脚尖峰带进
身体速度。

`StrideLockedVelocity`（`--stride-lock`，**默认关闭**）在运动循环里把身体水平速度直接
写成支撑脚步幅：视觉零滑移，但它绕开接触冲量预算（16 m/s² 的转向是 12–14% 支撑相
占空比提供不了的），观感是浮空转向，仅保留为 A/B。

### 移动相机转向的支撑脚 pivot 锁

`UpdateTurnPivotLock` 在相机转向且奔跑时，选**载荷最大**的支撑脚，用
`FootAnchorLock`（`MaxWeight=0.90`、0.04 s 渐入、0.10 s 渐出、`BreakDistance=0.22 m`）
把鞋底锚在世界里，让身体绕它转。落地当 tick 就锚：奔跑支撑相只有 5–7 tick，等
`StanceTicks ≥3` 再锚会把落地那两 tick 的 1.2 m/s 横向速度漏过去（探针的横向速度
峰值就落在这两 tick）。只改显示姿态；探针与内核探针偏移都从显示姿态取，所以内核
看到的也是被按住的脚。只服务奔跑：走路的支撑相占空比高，锚定会和动画抢脚位
（实测走路相机转向的驱动脚滑移从 0.79 涨到 3.3 m/s）。`--no-turn-pivot` 可 A/B；
实测奔跑相机转向的支撑脚横向速度 ≤0.20 m/s（旧 0.61–0.82），内核驱动脚滑移
P95 0.07 m/s（旧 0.18）。

### 双支撑副脚锚点的断裂判据

`UpdateSecondaryFootLock` 用同一份 `FootAnchorLock` 做慢速双支撑副脚；默认关闭
（`--secondary-foot-lock` 才开）。锚点在世界上固定，而减速/收跑时身体相对支撑脚要
移动 0.1–0.3 m：旧实现没有断裂判据，两骨 IK 把腿逐渐拉直，释放那一帧整条腿弹回
（实测显示姿态关节加速度 170–460 m/s²，运行时动画本身只有 20）。现在
`FootAnchorConfig.BreakDistance`（副脚 0.18 m）在腿被拉直之前释放；断裂时把即将
渐出的槽贴到**当前脚位**，渐出期间 IK 目标与动画脚重合；同一只脚在渐出权重降到
0.15 之前不重锚。

### Animation Lab 站立 Turn 单脚 pivot

`--pivot-lock` 默认关闭，仅作为实验项。它按数据库 `FootPhase::Support` 选脚，经 `Animation::FootAnchorLock`
做世界锚点：锚定超过 0.4 s 按当前脚位重锚；换脚时旧锚点进入释放槽按 0.20 s 渐出、新锚点渐入（两套
锚点交叉淡化已实现）。但换脚/重锚时仍有 18–26 m/s 的脚速尖峰和 0.3–0.4 m 的显示姿态关节步长：权重
从 0 起，IK 仍会在第一 tick 就把脚拉向新锚点，软渐变消不掉位置跳变。因此仍是 A/B 项，不进默认路径。

它只修改最终 `DisplayPose` / `JointMatrices`，不写 `MotionReport`、搜索或运行时状态。

### ±180° 目标归一
`StepFacing` 的 `targetDelta = remainder(desired + turnProgress)` 在半圈处可能返回 +π 或 -π。之前 180° 转身在 progress 约 20° 时，+π 与负 progress 异号，被误判成相机反向而取消 TurnActive；随后控制器以 8 rad/s 无动画补转，表现为踉跄。现在 `targetDelta` 接近 ±π 时用 `turnProgress` 的符号归一，再判断 opposite/passed。

## 脚锁与重基

脚锁状态：Swing → Pending → Planted → Release → Swing。

释放条件：支撑丢失、锚点距离、法线角、根位移超阈值、传送/回滚、片段切换、超时、IK 不可达。

片段切换以前直接把 `HasAnchor=false`、`Blend=0`：脚锁的 IK 偏移不在 MM 过渡里，瞬间归零会让
脚从锚点弹回动画位置（“过渡丢失/硬切”）。现在切换片段时进入 Release，按 `ReleaseDuration`
渐出到新片段脚位，渐出期间不重锚。Animation Lab 默认不开脚锁（`--foot-lock` 可开）。

Crossfade 期间脚锁/重基不再直接读 target frame 的 FootPhase：Runtime 生成 effectiveFrame，按 blend 权重取 source/target 相位；source 或 target 任一为 Turn 片段时整段过渡都跳过脚锁，避免 Turn→Idle 时用 Idle 相位锁住 Turn 姿势。

IK 是两骨解析解（髋-膝-踝），极点取**当前膝盖方向**，保持动画原本的弯曲平面；固定世界 +Z 作极点会在侧后方向让膝盖翻面。超腿长时把目标夹到可达范围，但**锚点保持世界固定**，不再回收到当前脚位——旧做法会让“种植脚”跟随动画滑走（实测 7.5 m/s）。脚锁 IK 在模型空间，锚点存世界，报告锚点是模型空间，Bridge 再转世界。Animation Lab 默认关闭脚锁：当前 IK 在快速换向/宽站姿下会把膝盖横向拉出，先保证腿型；Turn 片段期间也明确不做脚锁。RM Turn 本身带 authored pivot；之前给 Turn 加位置 IK 会让支撑脚在 Support/Swing 间反复 release/replant（实测每 4 s 9–26 次），产生腿部抖动。脚锁单测与引擎路径保留。

地面重基：

    d_i = n_i · (f_i - q_i)
    c_i = n_i · up
    h_embed = clamp(-min_i(d_i / max(c_i, eps)) - eps, -maxEmbed, 0)
    l_i = clamp(max(0, -(d_i + h_embed * c_i)), 0, maxLift)
    p_i = f_i + h_embed * up + l_i * n_i

只对 FootPhase::Support 的脚做重基；摆动脚向下扫掠也会命中地面，若参与会把根拉到摆动脚高度，进而把支撑脚推穿。

### Animation Lab 显示层接地（2026-11）

Animation Lab 在 `GetFinalPose()` 之后、写回 `AnimationPlayer` 之前，对**显示姿态**做
支撑面探测、显示根重基与逐脚竖直 IK。它只写显示姿态的根局部平移、踝旋转与腿局部旋转，
不移动 `Movement.Position`，也不写查询、搜索、`MotionReport` 或运行时脚锁状态。

1. 每只脚在**球部 / 跟部 / 脚底中点**各投射一条向下探针，起点在脚底上方 0.24 m（一级
   台阶），向下 0.60 m：脚上方的更高踏面与悬空平台不在窗口内。点的位置属于刚体，由绑定
   姿势的鞋底平面转到踝局部空间后在运行时随踝旋转——宿主没有跟骨（`Heel` 回退成踝），
   把同一个 `SoleOffset` 直接加到球/踝关节会产生一高一低两个错误点。
2. 静止位移取三点里**最大**的那个：脚是刚体，踩在能踩到的最高支撑面上才不会有点插进
   更高的面；趾尖悬在下一级之外时仍由脚跟所在的那一面支撑。
3. 接触状态由几何判据维护，不读运行时足相位（连续 8 向混合与惯性化过渡时相位属于所选
   帧，与显示姿态不一致）：最大静止位移落在 `[-0.04, +0.05] m` 即接触；离地要同时超过
   0.25 m、0.08 s，且脚在**模型空间**没有以 >0.3 m/s 上升（胶囊跨级时模型里不动，真正
   抬脚才上升）。接触期间冻结支撑平面：没有水平脚锁时支撑脚会随身体在踏面上滑动，滑过
   踏步边缘后新测的支撑面低一级，不冻结就会让根每级台阶沉 0.18 m。平面锚在决定静止
   位移的探针命中的支撑点上，不取脚参考点：脚掌俯仰时参考点高出鞋底 7–8 cm，锚错会把
   平面冻在半空，随后整只脚被抬起来（“一移动就浮空”）。
4. 显示根承担两件事，规则不同：

   * **离散跳变**（跨级 / 抬步 / 下台沿）：判据是**几何**的——
     `jump = Δbody_y − (−n_xz·Δp_xz / n_y)`，`n` 是**身体**脚下的支撑法线（宿主随输入给出，
     取不到时回落到逐脚法线平均）。坡面上第二项正好等于身体的抬升，`jump ≈ 0`，根不动；
     踏面上法线竖直、第二项为 0，`jump` 就是一整级。整段同帧吸进根（限幅 ±一级台阶），
     随后按 `max(RootRiseRateMps, 水平速度 × RootRiseRatePerSpeed)` 释放，并叠一条
     `RootAccelerationMps2` 加速度上限。释放速率要随速度放大：台阶间距固定，步频与水平
     速度成正比（走路一级 0.33 s、冲刺 5.5 m/s 时 0.064 s），固定 1.6 m/s 在冲刺上楼梯时
     每级只能放掉一半，欠量积到吸收上限、可见高度就在上限处跳一整级。固定阈值（旧口径
     `|Δbody_y| > 5 cm`）在冲刺上 32° 坡时每 tick 都成立，根被一路吸到下限再弹回——坡上
     "上下抖"的另一半来自这里。
   * **追脚**（`RootFollowFeet` / `RootFollowFeetOnSlopesOnly`）：动画子集（身体高度来自中心射线）
     一律追；融合档只在**倾斜**支撑面上追（坡上微蹲，把够不到地的后腿放回可达范围），平地与
     踏面上不追——那里身体已经精确贴地，追脚只会把曲线拽回锯齿。追脚的
     参与窗口：连续行走 6 cm、同一层地面 1.5 cm（接触闩锁会保留刚离地的脚 0.08 s，否则每步
     起步会把根拽下 3–4 cm）。这条路径保留 RootHalfLife 低通 + 1.6 m/s 限速 + 20 m/s² 加速度
     上限：根目标是多只接触脚里最低的需求，换脚/接触闩锁切换时它会阶跃，只限速度会让根逐帧
     在 ±1.6 m/s 之间翻（后向步态显示根 209 m/s²、关节 0）；加速度限幅后 S 173。旧实现所有
     向下修正都瞬移，后向步态的脚高抖动被写进显示根，整具姿态一帧沉 3–5 cm（direction-probe
     的 S/SA 显示姿态加速度 282–290 m/s²，关掉接地后只有 101；平滑后 S 209、SA 222、W 94）。

   胶囊/显示根本 tick 有竖向瞬移时，支撑脚的小修正同帧生效，脚原地不动。
5. 逐脚把整只脚送到支撑面 + 6 mm，抬脚/落脚共用 3 m/s 限速，IK 被腿长夹紧时补抬一次
   （补抬量只按胶囊的真实跨级放大，不按显示根的低通移动）；接近腿长上限时按剩余余量把
   抬脚量平滑缩到 0（软腿长上限，避免硬夹紧点在两帧间跳变）——后向步态 SA 的显示姿态
   加速度从 222 降到 177 m/s²。
   **度量点与探针统一到可见鞋底**（`FootSoleMid`，随踝旋转）：探针、逐脚 IK 的度量、
   悬空量、安全网与调试输出读同一套几何，`FootSolePoint` 只作为两骨 IK 的驱动点。
   摆动脚的下降由**一条连续**的律负责（目标 = 离地量 × 软落位权重，接地时权重 = 1）：
   旧口径由三条门限通道各写一次（`approaching` 门、接触窗口、软吸附），在门限处互相打架，
   屋脊上实测单帧 4.8 cm 的"脚被猛吸到地上"。
6. 坡面**先转脚掌再判接触**：静止位移按当前脚掌姿态测量，脚掌不转到坡面时 32° 坡上会
   虚报 ±8 cm，接触闩锁与根都会追这个假误差。曲率修正按**相对当前支撑平面**的残差补俯仰/
   侧倾（平面地形残差恒为 0）；旧口径直接用两点竖直高度差构造法线，坡面上会把坡度算两遍。
7. **落位量在显示根写入之前测**，逐脚目标统一减掉根偏移：根最多吸一级台阶（0.30 m），
   写进姿势后鞋底可能已经沉到"短窗口看不到自己那层地面"的深度；旧口径的落位探针因此在
   32° 下坡打穿坡面、把脚下压 6.8 cm，而三点残差（按可见鞋底量）报 0 mm 穿透，没有通道去修。
8. **摆动脚的地形参考基线**：`lift = 脚下方支撑面 − 身体脚下地面 − 根偏移`（只向下），落地
   最后几厘米由 `SoftAttach` 权重过渡到完整落位。修的是"姿势身体相对"带来的额外悬空：
   22° 屋脊横穿实测 74 → **29 mm**、12° 36 → **11 mm**（`swingExcess`，平地为 0）。
   摆动脚的**净空上限**（foot placement）仍未实现：纵向走 / 冲刺的摆腿弧 20–30 cm 超出
   落位探针的向下窗口，这一档的残量按步态波动。

平地移动的根偏移在 ±2 cm 内，平地 90 帧 Idle 截图与关闭该层逐字节一致。融合档地形门禁
（`--fused-terrain-probe`）的坡面各档：支撑相悬空 ≤ 2.2 cm、鞋底穿透 ≤ 5 mm、支撑脚单帧
≤ 2.5 cm、跳变帧 0；屋脊横穿的任意相位脚位单帧 ≤ 4 cm（横移 / 屋脊两档 0 帧）。楼梯段支撑相
平均残差 −1 mm。它没有支撑脚水平锁、踏面落脚规划与脚掌棱边俯仰，台阶仍使用平地 Walk，
不是 authored 楼梯动画。

## Demo 集成

- Motion Matching 始终启用；WASD 相对控制帧移动，角色朝向由控制帧与转向速率决定。
- 启动时采样 Idle / Walk / Run / Jog / Crouch / Jump / Roll / Swim 等片段，构建运行时 DB；Sprint 片段不再采样。当前搜索排除 Jump/Land/Roll/Swim/Crouch，避免 locomotion 查询误选非循环动作。Run 资产缺失时 Shift 使用 UAL 的 8 个 Jog 循环。
- UAL1 只有前向 in-place 片段。方向补丁资产 `Demo/Assets/AIAnimationLibrary` 已移除，Demo 不再加载补充资产，缺失的 Walk 方向回退到运行时程序化生成。Back 为时间反转；StrafeL/R 保持躯干朝前，把每条腿的足参考绕髋旋转 ±90°，再用两骨 IK 放回同长度横向目标；TurnL/R 仍由 Idle root 在片段内旋转。运行时占位**不是动捕质量**，也不写出任何新资产。
- 每条 Walk/Jog 片段的目标速度来自数据库构建时的自身足部行程测量：
  Demo 的 `DirectionalSpeed` 按输入方向在八向速度表里插值（Walk 侧移 0.58、正向 1.07；Jog 正向 ≈5.5、后向 ≈4.7、侧移 ≈2.6/3.0 m/s；侧移/斜向以正向为上限），
  不再让所有方向共用 `MaxSpeedMps`。authored 速度按“2 × 足部峰峰值 / 周期”标定，支撑
  占空比大于 50% 的片段会被高估（前向 1.075 对 0.94、侧移 0.583 对 0.52），因此
  Walk 的 `PlaybackAlign` **对所有方向**启用（0.80–1.35、支撑脚平均速度、3/s 低通）；旧实现只在
  `GaitTarget > 0.8` 且下界锁死 1.0，侧移/斜向拿不到修正，正是“只有前进正常”的滑步来源。
- **Run/Jog 固定 1×**：`MotionQuery.PlaybackRateOverride > 0` 时，运行时直接按该速率
  推进片段，跳过 `bodySpeed / authoredSpeed`、`TimeScale` 与距离匹配钳位；Demo 对
  Jog/Run 片段（含 RunEnter/RunExit/SprintEnter/SprintExit）或 Sprint 意图填 `1.0`。
  因此加速、减速、制动、低牵引滑移只改变身体位移，不会让腿变慢/变快。身体速度仍是
  Jog 的支撑相步速（正向 ≈5.5、侧移 ≈2.6/3.0 m/s），但 authored 支撑脚行程与身体速度的差不再由播放率补偿；
  `MotionReport::PlaybackScale` 用于探针确认实际速率为 1.000。相机转向不降速、也不改
  播放率（Lean 快速转向直接拧身体/速度）；只有反向急停保持段会把播放率交给距离匹配。
- **侧移 Jog 目标速度**：`MotionFrame.Feet[].VelocityLocal` 已经保存逐脚模型空间速度。
  宿主在 `FillDirectionalSpeeds` 中对侧移片段取主发力脚（左移左腿、右移右腿）支撑相的
  投影速度中位数，作为该方向的 Run 目标速度；动画仍按 authored 1× 播放。副腿在主脚
  发力时悬空，不对它做脚锁或播放率重定时，避免接地抖动。
- **MM 方向过渡固定 1×**：旧 Demo 用“旧主片段 authored / 新 GaitTarget”补偿连续层，
  W→S 时旧 1.07、新 0.58 会把 `TimeScale` 瞬间抬到 1.84。宿主在 clip 变化、
  `TransitionActive` 或反向制动段把 `PlaybackRateOverride` 设为 1.0，过渡按 authored
  速率播完；Demo 内核在 W↔S 过渡中允许几何接触脚按新 wish 发力（A↔D 仍保留零请求
  急停保持段）。Backward 循环内的同片段搜索修正不再重开 inertialization；否则 21 tick
  冷却后的第二次帧修正会把腿从当前相位平移过去，形成 W→S 的第二下瞬移。
- 查询支撑面来自 HostCharacter.SubBodySupport，按 ProbeIndex/BoneNode 映射到左右脚；转换到模型空间。
- 环境代理来自 SceneCollision 的静态盒体（6 m 内，最多 8 个），查询/代价里参与 2D 椭圆与垂直范围罚。
- 足骨到鞋底偏移从 Idle 片段的趾/跟最低点标定（UAL 约 6 cm）；没有这个偏移时地面重基会把根向下拉 7 cm，脚锁随后不可达。
- 轨迹由当前速度 + 输入目标速度预测 0.2–1.2 s；集成模式的线性查询尚未接障碍截断，动画 Lab 使用共享预测器。
  Lab 在相机转向时沿**当前速度方向**外推，转速 = max(速度方向实际转速, 身体领先差角 × 2/s)，
  上限是身体转速；身体朝向可以转 0.64 rad/s，速度方向平均只转 ~0.2 rad/s（接触只在支撑相），
  用身体角速度画弧会让青色曲线与真实路径分叉（`--prediction-track-probe`：run_turn 2.16 m → 0.10 m）。
- facing 由水平速度方向按最大 8 rad/s 平滑；移动中跟控制帧，Run 的八向循环相对身体取方向权重，站立/原地转身才跟原始视角。
- 只有**没有 WASD 输入**且速度 < 0.2 m/s 时，朝向误差 > 60° 才带 TurnLeft/TurnRight flag；移动输入一出现就取消 turn 片段并恢复普通搜索。移动中的转向由 8 rad/s 朝向跟随（orientation warp）完成，不播 Turn90/180。
- 运行时最终 local pose 经 AnimationPlayer::ApplyLocalTransforms 写回；不再调用 legacy ApplyPoseReturn/ApplySubBodyIk。
- HUD 显示 MM 状态、MM 片段、代价、支撑面/环境数、过渡权重、根偏移；`--trace-mm` 额外输出当前代价、评估帧数、脚锁相位/释放原因、质量标记。
- 默认画青色查询轨迹和琥珀色选中候选未来轨迹；`--no-trajectory` 关闭。

### 回放/回滚

`MotionRuntime::SaveState/LoadState` 序列化当前帧、历史姿态、crossfade source/elapsed、脚锁、根账本、搜索节流、连续方向混合的平滑角与 `ForceSwitch`、以及上一搜索结果（状态版本 5）；测试在 180 tick 后保存、跑 60 tick、恢复再跑 60 tick，逐帧比较选中帧/代价/局部姿态。
连续混合角必须进快照：它在 tick 之间持续存活并直接决定 8 段权重，恢复后重新按目标角播种会让
连续行走的前几个 tick 与录制分叉。

### 已知限制

1. UAL1 的步态是 in-place，没有 authored strafe/turn/stop 片段。Back/Strafe 由独立补充资产提供（程序化生成，可单独替换），Turn 仍由运行时程序化生成；它们都是**内容占位**，要达 3A 观感必须替换为真实 directional 动捕或生成式动画，并保持片段命名/tag 契约。`--rm` 只解决水平 root 位移消费，不改变内容质量。
2. Demo 的支撑面/脚锁仍在收敛；方向片段会通过 IK 目标夹紧避免 FootUnreachable，但会出现 `FootLockClamped`（目标超出腿长被夹紧）。程序化 turn 片段明确禁用种植；IK 目标夹紧后把脚锁锚点回收到实际可达脚位，避免重复夹紧。120 帧侧移实测 FootUnreachable=0、根夹紧=0，脚锁夹紧 5 帧；重基内部目标夹紧不再误报为 FootLockClamped，实际穿透仍由 RebaseClamped 报告。真实资产调参仍需继续。Animation Lab 默认关闭脚锁时，脚滑门禁改按数据库 Support 相采样，并用稳定样本的平均世界速度判定；它不是脚锁质量的替代。
3. 环境代理只覆盖 Demo 的静态盒体；三角面/移动平台/复杂网格要由宿主扩展。
4. 长时程已升级为 **bounded recursive beam rollout**：top-K 候选沿外推未来查询做多段贪心搜索并按折扣累计代价；仍不是全展开的穷举 beam。
5. LMM、完整 Stage C 权限/高度请求回写不在本次范围；回放/回滚已实现。

## 2026-10 连续性修复

本轮针对“过渡不连贯/脚滑”做了完整链路调查，根因不是单一参数，而是多个模块耦合：

1. **one-shot 末帧采样回绕**：`AnimationPlayer::SetTime` 已按 `SetClip(..., Looping)` 区分循环/一次性；一次性片段在 duration 处 clamp 到末帧，不再折回第 0 帧。MotionAdapter 仍用 duration−0.1 ms 采样末帧，双保险。
2. **原地脚特征漂移**：DatabaseBuilder 把合成 RootDelta 累加进 RootPosition，再用脚绝对位置去减；Walk 循环内脚特征漂移约 1.4 m。原地片段 RootPosition 保持 0。
3. **轨迹方向特征语义错误**：特征 6–11 用了位移方向，查询侧用的是角色朝向；纯侧移因此永远匹配不上 Walk_L/R。改为朝向。
4. **查询姿态被脚锁污染**：查询读 FinalPose，脚锁把支撑脚速度改成 0，搜索据此换帧，再触发脚锁，形成反馈。Runtime 新增 QueryPose/QueryHistory，搜索只读原始目标姿态。
5. **当前帧被排除**：同片段当前帧前后 N 帧被过滤，当前帧永远不是候选，搜索只能跳到远处相位。当前帧保留，同位置切换改为抑制而不是过滤。
6. **根账本积分爆炸**：Blended 模式把 residual 每帧累加，2.7 cm 残差积到 45 cm，每帧 clamp 并清空脚锁。改为低通到单帧 residual。
7. **inertialization 角速度积分错误**：把 dt 直接当旋转角，零角速度也绕 fallback 轴转 dt，偏移永不收敛；固定时长 Reset 还会丢掉可见残余。改为 |ω|·dt 积分，移除硬截断。
8. **脚锁锚点空间错误**：锚点存模型空间，角色前进时锚点跟着模型走；IK 夹紧后还把锚点回收到当前脚位，种植脚实测 7.5 m/s。锚点改为世界空间，只锁水平，夹紧不回写锚点。
9. **IK 极点翻面**：固定世界 +Z 作 pole，侧后方向膝盖翻面。改用当前膝盖方向。
10. **搜索抖动**：30 Hz 搜索 + 0.78 阈值 + 8 tick 冷却导致过渡未收敛就被覆盖。Lab 改为 10 Hz、0.82、12 tick，并加方向项；cardinal Walk 稳定 4/4。对角变体 body yaw 平均 20°–45°，与相机朝向 strafe 不一致，默认用 `ClipTag::Diagonal` 排除。
11. **对角 Walk 的朝向约定不一致**：UAL2 的 Fwd_L/Fwd_R/Bwd_L/Bwd_R 平均 body yaw 为 20°–45°，不是“躯干朝前”的 strafe。把它们和相机朝向混用会直接产生罗圈腿/膝内扣。默认只启用 4 个 body-forward cardinal Walk；`--diagonal` 仅用于对比。
12. **转向策略（C）**：站立转身身体 yaw 只由 Turn 片段 root motion 改变，控制器**不写身体 yaw**。旧实现用 2.5 rad/s 追相机，Idle 里整只脚会在地面扫弧（滑步），而且 turn 片段永远等不到起手条件。分档按“片段终点角最接近请求”选：≤45° 只做头/腰 twist（腰→胸→颈→头，骨盆/脚不动）；45°–133° 完整播 Turn90（终点约 92°）；>133° 完整播 Turn180（终点约 172°）。剩余角由头/腰 twist 承担并**限幅 45°**——旧实现把 140°/160° 的 48°/68° 剩余角全压到脊柱，就是“拧成麻花”。片段整段播完，不按剩余角截断（截断会在抬脚相掐断片段，末帧关节跳变 0.24 m）；到末帧才 `RequestSearch` 回 Idle，之后相机仍有 >45° 剩余时，冷却 0.2 s 后再起一段。峰值角只用于 Turn90/Turn180 分类。新请求/取消时 `CancelTransition` + 搜索：Idle 的 350 ms 帧切换过渡会把 0.25 s 的请求窗口整段挡住。默认从 `UAL1_RM` + `UAL2_RM` 合并 Turn：采样时剥离 pose 的 root yaw，保留 `AuthoredRootYaw`/`RootYawDelta`，运行时把 root yaw 加回角色 yaw。移动中不播原地 turn；移动输入会取消 turn 并强制切回 Walk。
13. **过渡改为 O3DE 式双实例 crossfade**：source/target 两个播放游标都继续推进；每 tick 直接混合 pose（Translation/Rotation/Scale），并用**同一个权重**混合两边的 `RootDelta` 与 `RootYawDelta`。不再用单目标偏移衰减，也不会把已经应用的 root yaw 重新缩放。搜索冷却覆盖整个过渡。取消 turn 时使用 `ForceSwitch`，不再被 18% 改进阈值卡住。
14. **Lab 过渡改回 inertialization（target 全速 + 衰减偏移）**：crossfade 把 target 速度按权重从 0 拉到 1，方向切换时偏移还要在 200 ms 内把脚从旧相位拉到新相位，实测过渡踝速度是稳态 1.86–2.01×。Lab 现在默认 `UseInertialization=true`、350 ms（Turn 200 ms、起步 180 ms）；target 全速播放，切换瞬间的显示姿态差作为偏移按 smoothstep 衰减，旧 pose 用上一 tick 的 FinalPose，连续切换不跳变。350 ms + 直接 cardinal 切换实测踝速度 1.12×、过渡步长 0.041 m；crossfade 仍可用 `--crossfade` 回退。
15. **步行 W/S/A/D 直接切动画，不再扫圆**：旧速度方向限速 2.5 rad/s，满速 W→S 会沿半径 0.48 m 的半圆掉头，W→A 扫四分之一圆。现在速度直接向 wish 向量加减速、身体只朝控制帧：W→S 输入当 tick 请求新方向，接触脚先刹旧动量再推新方向并切 `Walk_Bwd`，W→A/D 直接侧移切 `Walk_L/R`；MM 方向过渡固定 1×。`--fore-aft-probe` 门禁 body 漂移 < 0.20 rad、S 横向 < 0.30 m 且后退 > 0.50 m、过渡播放率 1.00、接触脚反向发力，A 左移 > 0.40 m，末片段必须是 Bwd/L。
14. **原地转身腿抖**：Turn 片段期间额外开位置脚锁，会让支撑脚在 Support/Swing 间反复 release/replant；`--turn-probe` 实测每 4 s 有 9–26 次 lock 相位切换，膝/踝方向反转 7–14 次。RM Turn 自带 authored pivot，因此 Turn 期间关闭脚锁：lockChanges=0，方向反转降到 2–7 次，jointStep 0.04–0.07 m。若后续要更硬的脚底接触，应做“单脚固定支撑 + 朝向锁”的专用 pivot，而不是重新启用通用 FootLock。
15. **Turn 起始 root yaw 改为逐帧 delta 混合**：不是把“累计 yaw × 权重”回缩（那会让身体 yaw 倒退），而是每帧把 source/target 的 `RootYawDelta` 按同一 blend 权重混合后再累加。这样起始帧不会出现模型先完整转、腿还在 Idle 的拖拽。
16. **Turn180 中段拐腿**：UAL Turn180 的膝横向偏移约 0.157 m 是 authored 的，**不会**因为片段被截断而消失；旧实现让 140°–160° 播 Turn90，把 48°–68° 剩余角压给脊柱（麻花），并用“截断片段”回避宽膝帧，结果末帧关节跳变 0.240 m。现在按“片段终点角最接近请求”在 133° 处切换 Turn90/Turn180，片段整段播完，剩余角限幅 45° 交给头/腰；140°/160° 的显示膝横向 0.158 m（门禁 0.18）、关节步长 0.039 m。
17. **FootPhase 抖动/crossfade 相位错配**：接触标注增加 2 帧迟滞；crossfade 期间脚锁/重基使用 source/target 加权的 effectiveFrame 相位，source 或 target 为 Turn 时跳过脚锁。
18. **Turn 收尾倒迈**：站立 Turn 结束的下一帧用 `MotionQueryFlagIdle` 强制只搜 Idle，避免 Turn 末帧脚特征选中 Walk_Bwd。
19. **启动鼠标 warp**：窗口进入相对鼠标模式时，后端可能补发大 xrel motion，瞬间把相机/角色转 90°；Lab 在切模式/重新获得焦点后的 150 ms 内忽略鼠标 motion。

## 2026-11 方向性脚滑与膝抖修复

“只有前进正常”不是参数问题，而是五处独立缺陷叠加：

1. **authored 速度按占空比高估**：`MeasureInPlaceSpeed` 用 `2 × 峰峰值 / 周期`，支撑占空比
   大于 50% 时比真实传送带速度快 `1/(2·duty)` 倍（前向 1.075 vs 0.94，侧移 0.583 vs 0.52）。
   身体按高估值移动而动画按 1× 播放，脚必然被拖着滑。
2. **播放率对齐被门禁掐死**：`PlaybackAlign` 只在 `GaitTarget > 0.8` 启用、下界 1.0，侧移
   永远拿不到“脚太快则降速”的修正；斜向需要的 1.3× 又被宿主的 1.20 上界截断。现在对所有
   步态启用、上下界 0.80–1.35、脚速取**所有 settled 支撑脚的平均**（换脚连续）、3/s 低通
   （旧 6/s × 载荷最大脚会随换步摆动成腿抖）。
3. **距离匹配钳位位置错误**：旧代码先钳 `body/authored` 再乘 `TimeScale`。主片段与当前方向
   不一致时（侧移/斜向的主片段可能仍是 Walk_Fwd），`body/authored` 撞 1.5 上限后被截断，
   `TimeScale` 补不回来；钳位改为作用在**最终**播放率上。
4. **连续层脚相位取自主帧**：8 向混合显示的是四条片段加权的姿态，报告却沿用主帧的
   `FootPhase`。主帧通常是进入连续层时选中的方向，方向一变相位就与显示姿态不一致，内核
   接地门控、§13.6 滑移分母、播放率对齐全部读错。`MotionRuntime` 现在按同一组
   Catmull-Rom 权重混合四条片段的 Phase（`BlendFootSupport`），报告相位取混合结果；
   落点 `Anchor` 也取显示姿态的脚参考点。
5. **两骨 IK 极点翻面**：腿接近伸直时膝偏移几乎与髋→踝轴共线，投影后的极点方向由毫米级
   噪声主导；旧实现按“10% 大腿长”硬切到角色前向，阈值两侧两帧之间膝盖翻面（修复前实测
   显示关节加速度 430 m/s²）。现在按伸直程度**平滑**让模型前向接管极点，阈值处没有方向
   硬切换（`--direction-probe` 的 `displayAccel` 从 430 降到 142，八向关节步长 ≤ 0.074 m）。
6. **播放率跟随内核身体速度**：融合档的身体速度由接触冲量/摩擦积分，逐 tick 有接触纹波
   （侧移实测 0.54–0.63 m/s）。旧实现拿它算距离匹配，腿的步频跟着接触抖。`MotionQuery`
   新增 `PlaybackSpeedMps`，宿主填独立积分的 `GaitSpeed`；搜索/方向混合仍读 `Velocity`。
7. **换向响应跟身体动量**：连续方向层默认读身体速度；融合档的身体速度要先把旧动量
   刹掉才转，WASD 反向/侧移的手感“粘滞”。`MotionQuery.SteeringDirection` 让方向层直接
   跟随输入意图（宿主填 wish），身体仍按物理加速；W↔S 先走零请求急停保持段（奔跑 0.30 s），
   保持段内查询仍跟新 wish、请求速度为 0，
   A↔D 仍由急停保持段先刹停（`--quick-stop-probe`：方向层开始转时的速度 0.44 → 0.005 m/s）。
8. **反向输入的制动被推力抵消 / 制动系数不足**：旧实现把新 wish 直接作为请求速度，推进与
   制动同一 tick 作用，后摇被反冲掉；后来只在奔跑段给了一份 `μ_b·N`，走路换向与前后反向
   仍只剩地形牵引 `μ_k·N`。现在：反向输入先进入零请求保持段（走路 0.10 s、奔跑 0.30 s，
   奔跑保持段播 Walk 以获得接触脚），内核在 `Intent.Braking`、方向误差 >0.35 rad 或入弯
   刹车时按 `μ_b·N`（`BrakeCoefficient=0.70`）沿旧速度方向补强制冲量。实测峰值减速度
   走路 A→D 1.23 g、W→S 1.42 g；奔跑 W→S 1.41 g、5.5 m/s 在 47 tick（0.78 s）内停住
   （`--key-brake-probe`）。`--no-reverse-brake` 可 A/B。
9. **腾空段被算进 §13.6**：跑步有腾空；旧累计口径把腾空的身体位移除以 0 动画行程，比值
   跳到 1.5–2.2（看起来像滑步）。现在只在有支撑脚的 tick 累计分子/分母；286 个腾空帧的
   比值上限从 2.2 收到 1.0。`LabFootContact.BodyForceNewtons` 暴露每条腿的净推进力，
   各腿之和 = 身体推进；Run/Jog 非侧移固定走支撑脚步幅驱动（无 CLI 开关；
   侧移片段两脚行程本身不对称，步幅驱动会把身体速度拉成 0.53–0.60）。
10. **内核速度伺服是 bang-bang**：请求加速度取 `速度误差 / dt` 再被档位上限截断，误差再小也
   顶着上限推/刹；接触摩擦再叠加一次，侧移形成 2 tick 极限环——身体速度 0.55↔0.62 m/s 每帧
   交替（`--direction-probe` 的 `bodyStep` 等于整个速度差、`range` 只有 9 cm）。改为比例 +
   死区（响应时间 0.18 s、死区 0.02 m/s），请求速度在内核档改为开环 `wish × GaitSpeed`；
   八向 `bodyStep` 全部归零、侧移稳定在 0.58 m/s。材质摩擦 A/B 需要步进力请求，探针把它
   设回 0（一 tick 追平），否则量到的是控制算法而不是 μ。
11. **键位换向扫过整个 8 向周期**：A→D、W→S、WD→A 这类 ≥90° 换向，旧实现按 6.5 rad/s
   把方向角扫过去，姿态会依次经过 W/S 等中间片段，玩家看到的是“完整走了一圈八向动画”。
   `LocomotionBlendConfig.SnapAngleRadians` 在达到阈值时直接切到目标方向，并起一次短
   inertialization（`SnapBlendDurationSeconds` 0.18 s）；45° 相邻方向仍走 Catmull-Rom。
   `--input-buffer-probe`：A→D 的方向层单 tick 跳 3.14 rad、过渡 11 tick；WA→S 跳 2.36 rad。
12. **键盘换向的松键噪声**：WA→S 常先松开 A（原始方向短暂变成 W），或全松开几帧再按 S；
   旧实现把这些过渡帧当成真实方向，动画要么扫过 W，要么掉回 Idle。融合档新增局部方向
   去抖：纯按下换向立即采纳（A→D、W→S 不延迟）；松键引起的候选方向需稳定 40 ms；全松后
   保留 100 ms 的“土狼”方向。去抖在控制帧做，转视角不会延迟。`--input-buffer-probe`：
   WA→S 的 W 过渡 0 次进入移动、全松 3 帧不掉 Idle、最终 S 误差 0。
13. **快速 WASD 来回蠕动仍在移动**：反向急停原来只在“空闲且当前速度 >0.25 m/s”
   时触发，保持段内再次反向不会重置，快速 A/D 会在两次保持之间漏出 1–2 帧推进。
   现在**每次反向都重置** 0.10 s 制动段且不看当前速度。旧实现还在首次起步和 ≥90°
   换向压 0.08 s 推进前摇，身体停住、腿在旧方向以低播放率迈步：起步种植脚速度 1.29 m/s、
   90° 换向出现“站一下再走”。前摇已移除，首次起步与 45°/90° 换向当帧进入 Walk；
   奔跑不再有冲刺专用的快速换向制动：与走路共用同一套 >90° 反向急停、连续 8 向层
   与播放率下限。90° 的 WASD 换向（WA/WD）不会额外压住推进，身体继续按 Run 8 向
   混合转向，不会定格成 Idle。
   奔跑收跑：`SprintAccelerationMps2=10`、`SprintDecelerationMps2=18`；反向
   `SprintBrakeSeconds=0.30`（走路 0.10）。速度 <0.80 m/s 退 Walk，>0.50 m/s
   再进 Run，避免 Jog 在 0.2× 下摆腿半秒、支撑相不出现。
   `--jitter-probe`：周期 1/2/4/8 tick 的净位移 0.000/0.000/0.001/0.028 m，主动冲量
   0/0/2.9/35.5 N·s；走稳 0.58 m/s 后快速 A/D 只再滑 0.018 m、末速 0.00；奔跑
   ADAD 的动画在方向过渡中保持 1×，WSWS 在输入当 tick 按新方向发力，因此允许末速非零，
   门禁只守净位移/不跑飞/不切 Idle（μ=0.9 + 腾空，接触物理的停止距离）。
   另一个同源观感是“动画慢放/卡住”：身体被制动段压到 0 时，距离匹配把 Walk 钳到
   0.2×；上一版把查询强制切 Idle，结果连续层在 Walk/Idle 之间反复开关，实测单 tick
   关节跳变 0.65 m、Walk 占比 61%。现在不切 Idle（`--opposite-probe` 融合档
   Walk/连续层 120/120、片段切换 0），方向过渡固定 1×：
   不再把播放率压到 0，也不会在身体还带速度时切 Idle；Walk 正常步态仍保留 0.2× 下限。
   `--jitter-probe` 连按 Walk 120/120、Idle 0、方向过渡 brakeScale 1.00、
   jointStep ≤0.093 m；`--quick-stop-probe` 反向段 Walk 60/60、Idle 0、方向过渡 1×、
   jointStep 0.075 m；种植脚世界速度均值/峰值 0.30/1.23 m/s。A↔D 仍是 authored 急停；
   W↔S 由接触脚在新方向主动发力，过渡中脚可能短暂滑移，这是“输入即发力”的代价。
   不是站立 Idle 或固定 0.65× 空转。

### 2026-11 发力前摇与支撑相

融合档的主动冲量原来只检查 `SupportedFootCount`，并在所有 GateOpen 接触点之间按
`N_k` 分摊：刚擦地、还没进入 Support 的摆动脚也会分到一半推力；表面速度又写给了
所有探针，脚还在落地/抬脚时身体就被“传送带”拖着走。结果是主动冲量发生在腿踩实之前，
支撑脚从第一帧起就被地面拖着滑。

现在顺序是：

1. **支撑相门控**：只有 `Stance`（内核接触 + 动画 Support）的探针参与推进与表面速度；
   摆动脚写身体速度，不推也不拖；请求速度为 0 时写 0，让仍接触的脚参与制动。
2. **第一只支撑脚即满力**：没有 `Stance` 时不发力；第一只脚进入 `Support` 后
   `forceCharge=1`，冲量按 `Stance` 探针的 `N_k` 重新分摊，上限是 `μ·N/m`，
   不再把第一次落脚乘成蓄力进度的一半。Run 起步速度 <2 m/s 且第一次支撑时，
   请求加速度至少 8 m/s²，避免请求速度还在 `GaitSpeed` 0.5 m/s 斜坡上时接触力只有几十牛。
3. **起步播放率**：Sprint 起步 0.8 s 内且实际速度低于 `GaitSpeed` 的 85% 时，
   播放率暂跟 `GaitSpeed`，避免身体被接触力压到 0.5 m/s 时动画掉到 0.2×；
   实际速度追上 85% 后交还距离匹配。旧逻辑在 `actual≥0.60` 硬切到实际速度，
   播放率会从约 2.8× 一帧掉到 0.67×，动画出现突然抽慢。

`--start-probe`（融合档）新增 `preStance=0.000`、`forcePreStance=0.00` 门禁：
首次 Stance 之前身体不得位移、主动加速度必须为 0；起步种植脚速度 0.88 m/s。
`--direction-probe` W 向支撑脚世界滑移均值 0.220 m/s、显示关节加速度 117 m/s²；侧移/后退的
`plantDrift` 仍是 UAL 内容自带的落地拖拽（A 0.34、S 0），需要 authored 侧移或
foot placement 才能继续下降。

### 2026-11 奔跑换向不再误判 Blocked

`UpdateMovementBlocked` 用“实际位移在新 wish 方向上的投影”判断撞墙。奔跑中按 A/D 或
W+A/W+D 换向时，身体还带着旧方向动量，沿新 wish 的投影会短暂接近 0；连续 0.10 s
后 `Blocked` 触发，查询被强制 Idle——观感就是奔跑换向时闪一下 Idle 动画。

根因不是宽限期不够，而是 `UpdateMovementBlocked` 把“沿新 wish 的位移投影低”
当成了撞墙；平地换向时身体还带着旧方向动量，这个投影本来就会接近 0。现在：

- `ResolveHorizontalCollisions` 返回本 tick 是否真的发生碰撞，只有
  `InCollisionBlocked=true` 才允许累计 Blocked；融合档内核不走场景水平解算，
  `StepMovement` 直接传 false，因此平地换向不会再有 `Blocked`。
- `forceIdleQuery` 仍要求 `horizontalSpeed < 0.20 m/s`，贴墙滑行时即使
  `Blocked` 也保持 Jog/Walk，播放率跟速度。

实际录制（941 tick）里 `Idle_Loop` 215 tick；171/596/801/889 tick 处
速度 2.5–2.8 m/s、`blocked=1`、`headOn=0`，就是平地假阳性。修复后同一份
输入重放只剩开头 17 tick Idle，Jog 871 tick。`--sprint-probe` 的 W+Shift→A+Shift 片段新增 `idle_run` 门禁：
修复前 13 tick Idle，修复后 0；同一份 941 tick 录制修复后 Idle 只剩开头 17 tick。
   `--jitter-probe` 另加合成回归：没有碰撞时平地位移 0 会清掉 Blocked，真实碰撞
   连续 0.10 s 才置 Blocked；速度 2.0 m/s 时 `idle=0`，速度 0.10 m/s 时
   `idle=1`。

**残余（内容层）**：`--direction-probe` 的 `plantDrift`（一次接触最低鞋底点的净水平漂移）
给出肉眼可见的滑步量：前向/斜向 0.02–0.04 m，**侧移 0.28–0.32 m**。侧移片段在落脚后的
0.1–0.2 s 内鞋底仍随身体平移，这是 UAL2 侧移片段自带的落地拖拽；播放率、相位、钳位都
是整段步态的常数，消不掉逐帧的局部滑动。运行时脚锁是唯一能修它的机制，但当前实现会在
连续层里把脚拉成 2.5–3.5 m/s（`planted`），不能默认开启。彻底修复需要干净的侧移动捕
（或程序化侧移重制）或真正的 foot placement；这一点直接决定“所有非前进动画”的手感。
身体速度的极限环、播放率纹波与膝极点抖动已在本轮修掉。

门禁：`CBLDemoJitterProbe`（`--jitter-probe`）覆盖快速 A/D 来回时的“腿不发力、身体不位移”；
`CBLDemoInputBufferProbe`（`--input-buffer-probe`）覆盖 A→D 直切换向与 WA→S 的松键
噪声/土狼时间；`CBLDemoFusedDirectionProbe`（`--direction-probe --scene flat`）逐方向检查位移方向、
支撑脚世界滑移、关节步长/加速度、片段切换/过渡、§13.6 比值与播放率对齐；实测八向
`slip` 0.968–1.101（后退略高，其余 ≤1.0）、`slide` 均值 0.19–0.33 m/s、`jointStep` ≤ 0.074 m、
`displayAccel` ≤ 217 m/s²。

```
ctest --test-dir Build/out/dev --output-on-failure
```

### 2026-11 原地转身滑步/麻花与奔跑制动的非物理急停

两个观感问题，两条独立的根因链：

**原地转身（Idle 场景）**。旧实现站立时用控制器 2.5 rad/s 把身体拧向相机：Idle 姿势里的
整只脚随身体在地面上扫弧，就是“滑步”；同时 `>85°` 才起 Turn 片段，剩余角（140°/160° 的
48°/68°）全部压给 spine/neck/head，就是“拧成麻花”。现在：

- 站立时控制器**不写身体 yaw**，身体角度只由 Turn 片段的 root motion 改变（`StepFacing`
  的 `appliedRate=0`）。
- 头/腰 twist 限幅 45°；更大的角必须由片段完成。片段按“终点角最接近请求”选：≤45° 纯
  twist，45°–133° Turn90，>133° Turn180（`TurnRequestPeakYaw` 只做分类）。
- Turn 片段整段播完，不按剩余角截断；到末帧才回 Idle。新请求/取消时
  `CancelTransition()`：Idle 的 350 ms 帧切换过渡会把 0.25 s 的请求窗口整段挡住，这是
  “慢速拖拽相机时角色完全不动”的原因。
- `--turn-probe` 新增支撑脚滑移（取鞋底更低的脚、排除过渡帧）、twist 上限与
  “身体+头/腰 = 相机角”的 facing 门禁；30°/45° 实测滑移 0.001 m/s。

**奔跑制动**。旧实现的“奔跑转行走/停止一帧刹死”来自一个竖直方向的伪影：胶囊是包含层
形状，脚腾空时没有接触点承担体重，重力在腾空相把 Z 速度累计到 **−4 m/s**（位置被包含层
压住，速度没有出口）。落地首帧的被动通道把这份入射动量当成法向冲量吸收
（m·|v_n| ≈ 327 N·s），摩擦锥 μ·J_n 随同一份冲量放大，一帧就能吃掉 3–4 m/s 水平动量
（`--key-brake-probe` 实测单帧减速 185 m/s²）。修法按规范 §9.4 的地面投影：胶囊贴地时用
`SetVelocity` 把竖直速度投到地面（真正离地/下台阶时保留重力），入射动量只在真实落地时
产生。修完单帧跳变消失（峰值 12–15 m/s²）。

顺带把制动链路补齐，让“转行走 / 停止 / 反向”走同一份接触预算：

- `Sprint.BrakeWalk` 期间查询强制 Walk（支撑相 55–70%，Jog 只有 12–14%）。旧实现只在
  0.30 s 保持段内把 `runBrake` 打开，动画仍是 Jog，腾空段没有任何接触点能制动。
- **只有掉头才切 Walk**：保持段按**动量**续期（速度仍 >1.5 m/s 且旧速度与新 wish 反向时
  逐 tick 续 0.05 s），并把 `BrakeHoldReverse` 冻结成状态；该标志在触发时写入、保持段
  期间沿用，不能靠逐 tick 的 wish 夹角重算——wish 在触发那一 tick 之后就被覆盖了。
  90°–135° 的切向变向（W→A、WA→D）只保留 0.30 s 短急停，**继续播 Jog 直接转新方向**：
  旧实现把它们也当成急停，WA→D 会掉到 0.29 m/s 并临时播 Walk；现在 walk tick=0、片段
  切换=0、最低 0.81 m/s 后立即恢复（`--run-steer-probe` 的 wa_to_d 场景）。代价是切向时
  前向冲量保留更久：侧移入口的前向漂移 4.6 m、主发力脚滑移峰值 2.0 m/s，对应门禁按
  1.10·v 与 0.40·v 重新标定（旧值是“先刹成 Walk”时代的）。
- `--key-brake-probe` 新增 `run_walk`（松 Shift）与 `run_stop`（松键）场景，并给所有场景
  加 30 m/s² 的单 tick 跳变上限（旧实现 185 m/s² 会直接失败）。实测 5.53 m/s：转行走
  44 tick（0.73 s / 3.33 m）、停止 50 tick（0.83 s / 3.06 m）、反向 47 tick（0.78 s /
  2.54 m），峰值减速度 1.2–1.5 g；90° 奔跑换向（W→A）不制动、保持 4.55 m/s。
  松 Shift 的目标减速度也从 18 收到 8 m/s²（与步行同量级）：融合档由接触封顶，纯动画
  子集不再出现“奔跑转行走一帧落回步行档”的双标准。
- **收油减速按身体速度重定时**：Walk 的 authored 只有 1.07 m/s，默认 1.5× 上限只能到
  1.6 m/s，5.5 m/s 的制动段支撑脚被拖滑 3.8 m/s。**松开冲刺意图后**目标速度低于身体速度
  （且 >1.3 m/s、非反向保持段）时，查询把距离匹配上限放到 2.45×、下限放到 0，播放率 = 身体速度：
  鞋底行程等于身体位移，观感是“刹车快速踱两步”。2.45× 是姿态门禁（单帧关节步长
  0.22 m）允许的上限（2.6× 实测 0.229 m 超限），更高只会换来摆腿尖峰。实测 5.53 m/s：
  转行走 42 tick / 3.18 m、脚滑 3.77 → **2.14 m/s**；停止 46 tick / 2.75 m、脚滑 2.84 →
  **1.91 m/s**；停止距离没有变长。步幅权威在重定时期间关闭（否则身体被当前脚速锁住）。

  判定必须带“已松开冲刺意图”（`!sprintRequested`）：Shift+W 中按 A/D 转 WA/WD 时，斜向片段
  的 authored 目标速度（4.5）低于当前前跑速度（5.53），旧条件把它当成收油减速，Jog 被距离
  匹配重定时到 0.91×、身体落到斜向目标后又跳回 1×——换向瞬间的“动画突然加速/减速”。
  方向变化不改变步态节拍：Run/Jog 在换向全程保持 1×（`--run-steer-probe` 逐 tick 门禁
  `PlaybackScale` 0.95–1.05）。

**已知限制：步态切换的脚滑（下一轮）**。收油减速（奔跑→行走/停止）与起跑斜坡（行走→
奔跑）的脚滑不是参数问题，而是内容/架构问题：

- **减速侧已按身体速度重定时**（上限 2.45×，见上）：滑移降到 1.9–2.1 m/s，剩余部分是
  5.5→2.6 m/s 的头 0.2 s（Walk 的重定时上限受单帧关节步长门禁约束）。要彻底归零需要
  5× 的播放率（步长 0.34 m）或一条 authored 的 Run_Stop。
- **切向急停的保持段让步幅权威让位给制动**：90°–135° 切向的保持段请求为 0（只制动），
  但步幅权威会在支撑脚稳定后把 0 覆盖成支撑脚后扫速度（正向推进），身体刹不住、腿仍按
  1× 跑——速度要掉到约 2 m/s 才“看起来刹住”，前半段一直滑。保持段关闭步幅权威
  （掉头 `BrakeWalk` 同规则），并把 Jog 按身体速度重定时（1→0.2×）：腿随身体收住，
  支撑脚与地面同速，观感是刹车。走路反向/急停不在此列（>2.0 m/s 才启用）。
- **减速段的支撑相表面速度取目标速度，不取加速包络**。请求速度就是内核的“跑步机表面”，
  用从旧速度插值的包络时它高于身体，接触会把身体往前拉——起步途中松 Shift 会出现
  “该减速反而加速”。表面直接停在目标速度（行走 1.07 / 停止 0），相对滑移始终为正，
  摩擦单调制动；到目标速度后过渡结束、回到正常包络。`--key-brake-probe` 的
  `run_walk_early`（步行 → Shift 18 tick → 松 Shift）锁定：减速段沿旧方向的投影不得超过
  释放瞬间 +0.05 m/s。
- **起步侧改用 authored Enter**：Jog 循环的支撑相只有 12–14%，从步行速度直接进 Loop 时
  身体浮空约 0.4 s、平均加速度只有约 2 m/s²、支撑脚滑 3.5 m/s。现在“行走中按 Shift”
  也播 `Jog_Enter` 的蹬地段（阈值 0.5 → 1.30 m/s），并跳过开头的蓄力蹲姿（阶段时钟与
  片段帧同步偏移 0.2 s，否则姿态与身体错开、蹬地段对不上接触）。实测：起步到 5 m/s
  27 tick（0.45 s）、起步段脚滑 3.54 → 3.05 m/s；保留完整蓄力时脚滑更低（1.72）但身体
  会在蓄力段停一下、且之后的相机转向/急停探针出现支撑相丢失，因此选跳过蓄力。
- **Walk 斜坡暂不启用**：斜坡期强制 Walk 家族（支撑相 55–70%）能消掉起步滑步，但交接
  回 Jog 时连续混合层丢了支撑相（两脚 DB 相位都变 Swing、`StanceFootCount=0`），身体卡在
  约 3.07 m/s 不再加速。需要运行时在“主片段家族变化”时重新同步连续混合的片段集/相位与
  `BlendFootSupport`；修好前起步用 authored Enter，斜坡代码不启用。

## 验证

    ctest --test-dir Build/out/dev --output-on-failure
    Build\out\dev\Demo\CBLDemo.exe --mode animation --headless --frames 600
    Build\out\dev\Demo\CBLDemo.exe --mode animation --monkey --seed 1 --no-diagonal
    Build\out\dev\Demo\CBLDemo.exe --mode animation --terrain-probe --scene course

Test/Animation/AnimationTests.cpp 覆盖数据库往返、InPlaceFacing/轨迹朝向、原地脚特征不漂移、AABB/BruteForce 同解、环境罚、RequiredTags 强制选择、递归 beam、过渡连续性/结束、脚锁世界锚点/种植/释放/禁用种植、IK 目标夹紧、重基平地/斜坡、运行时确定性、foot lock 不改变搜索选帧、checkpoint 回放、账本低通不累加；`AnimationRuntime.PlaybackRateOverrideIsIndependentOfBodySpeed` 锁定固定 1× 不随身体速度变化。CouplingBridgeTest.cpp 覆盖上行量化与 1 tick 闩锁。

## 当前验证状态

- `CBLAnimationTests`、`CBLDemo`（三种模式同一二进制）、`CBLAnimationBench` 均以 MSVC `/W4 /WX` 与 clang-cl 门禁构建通过。
- 本轮重跑全量 CTest：590/590 通过（MSVC + clang）；`AnimationRuntime.MaySearchThisTickMatchesActualSearch` 覆盖查询节流，
  `CBLDemoFusedDirectionProbe` 覆盖八向滑移/膝抖，`CBLDemoFusedQuickStopProbe` 覆盖反向急停与制动段 Walk，
  `CBLDemoJitterProbe` / `CBLDemoFusedOppositeProbe` / `CBLDemoFusedStartProbe` 覆盖连按反向、键盘对按与起步，
  `CBLDemoDirectionPredictionProbe` 覆盖 WASD 对齐直线、转视角圆弧与 10 rad/s 快甩限幅，`AnimationTrajectory.WasdChangeGoesStraightToWish` /
  `ViewTurnPredictionIsAnArc` 覆盖预测器本身。
- AnimationTests 与 CouplingBridgeTest 共 23 项通过（新增「空片段被跳过时其余片段仍可寻址」）；新增 crossfade 端点、轨迹朝向、原地脚特征、脚锁世界锚点、foot lock 不改变搜索选帧、账本低通不累加等回归。
- `CBLAnimationBench`：合成 DB 222 帧构建约 0.65 ms、AABB 搜索约 8.6 µs、单 tick 约 9.8 µs；3552 帧大库搜索约 67 µs、单 tick 约 105 µs；长时程大库约 1.1 ms（本机参考，不作为硬门槛）。
- Animation Lab：10 seeds × MM 全部通过，另 10 seeds × `--rm` 通过；cardinal Walk 4/4，Turn90_L/R + Turn180_L/R 全覆盖；`--spin` 快速点按/转圈诊断中 kneeLateral≈0.077 m、bad lateral frames=0、脚踝扭转 >1.2 rad 的帧为 0，移动中输入时选中 Turn 片段的 tick 数为 0。
- `--turn-probe`（C）：30°/45° bodyYaw=0、upperYaw=30°/45°、无 Turn 片段、支撑脚滑移 0.001 m/s、身体漂移 0.000 m；60°/90°/120° 完整 Turn90（body≈89，upper -29°/1°/31°，facing 误差 0）；140°/160° 完整 Turn180（body≈166、upper -26°/-6°）；180° body≈-170 + upper≈-10。头/腰 twist 全程 ≤45°（140°/160° 不再出现 48°/68° 的麻花）。Turn90 路径逐帧关节跳变 0.031 m、膝加速度 86 m/s²；Turn180 路径 0.039 m / 194 m/s²。慢速相机 30° body=0/upper=30；慢速 120° body≈90 + upper≈30；慢速 180° body≈178 + upper≈2。Turn 期间不做脚锁，lockChanges=0。
- `TURN_RETARGET`：先请求 180°，转到一半时相机收回到 45°；片段播完后 facing≈45°、`active=0`（剩余角由头/腰或下一段转向消化，不再卡在 Turn 里）。
- `--pivot-lock`（实验，默认关闭）：固定单脚在大角度仍会把膝/踝拉出体侧，因此不进入默认门禁；默认 `pivot=0`，腿部完全走 authored Turn/Idle。
- `--turn-move-probe`：W 保持移动并在 tick 90 把相机甩 180°；`maxYawRate=2.50`、`bodyVelAngle=0.00`、`nonForward=0`、`clips=2`、`turnMoving=0`、`jointStep≈0.072 m`；速度方向限速转向，始终 Forward Walk。
- 默认 Turn 片段来自 RM 资产：`RootYawDelta=±90/180`，pose 已剥离 root yaw，运行时把 yaw 加回角色。非 RM 片段只作为 RM 资产缺失时的 fallback（无 root yaw，不作为默认路径）。
- Demo 动画子集 600 帧 headless 冒烟通过；OpenGL 错误检查通过。仍有脚锁质量标记与真实资产调参项。
