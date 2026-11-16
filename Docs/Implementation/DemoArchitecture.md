# Demo 架构

## 一个 Demo，两个子集

`CBLDemo` 是唯一的 Demo 可执行文件。**默认模式就是融合档**：动画 Lab 的呈现、
Motion Matching 运行时与 CBL 内核位移层装在同一条主循环里。动画 Lab 与物理 Lab
不是并列的第三种程序，而是同一个 Demo 的两个**子集**：

| 模式 | 启动 | 包含 | 依赖 |
|---|---|---|---|
| 融合（默认） | `CBLDemo` | 动画 Lab + MM + 内核位移 + 接地门控 + 材质摩擦 + 滑移门禁 | Kernel + Animation |
| 动画子集 | `CBLDemo --mode animation` | 动画 Lab：UAL 角色、MM、探针、录制回放；位移走输入积分 | Animation（不启动内核角色） |
| 物理子集 | `CBLDemo --mode physics` | 胶囊代理 + 接触求解；`--headless` 打印 `StateHash` | Kernel + Host 适配器 |

`--mode` 由 `App/Main.cpp` 消费后从 argv 摘除，剩余参数原样交给对应主循环。
`--mode animation` 在解析后把 `ContactLocomotion` 置 false；显式 `--contact` 可覆盖，
用于在同一入口下对比融合档。

## 融合档的单帧顺序

```text
tick N
  1. InputCapture        键位/摇杆采样、相机参照系变换、键盘去抖（宿主 L0–L1）
  1b. InputMerge         MergeInputSnapshot：径向死区、模长归一、量化一次完成 → 8 字节快照
  1c. Intent             内核 MotionIntent：内核系单位方向 + 请求速率 + Sprint 按钮 + 时间戳
  1d. Authority          Arbitrate(locomotion, brake)：优先级降序 / actId 升序，给出本 tick 速率上限
  2. Gait                意图步幅速度（独立积分，不读身体速度）
  3. Stance              上一 tick 的逐脚支撑相（内核接触 + 帧 Support 标注，1 tick 闩锁）
  4. Force               接触预算 → T/R/F_slip/F_body；净推进 a_body = F_body/m 封顶请求加速度
  5. Kernel.Step         接触预算、摩擦锥、能量投影、collide-and-slide
  5b. GroundFollow       可站立面 / 低障碍不进阻挡 → 水平扫掠 → 向下吸附到支撑面（坡面与台阶）
  6. Sync                内核状态 → LabMoveState（模型原点位置 + 水平速度）
  7. Animation           MotionQuery（内核支撑平面、意图速度）→ MM → 姿态（脚锁默认关）
  8. Coupling            下行查询 + 上行报告 → CouplingScheduler：闩锁、根残差、姿态偏移、高度请求
  8b. Gait               MotionReport → §9.13 白名单快照（ProjectGaitState），单槽闩锁
  9. PoseAdjust          账本姿态偏移写进显示姿态根（Blended，有界）；锚点失效时释放脚锁/pivot
 10. FootGrounding       显示层坡面/台阶修正 + 脚部软吸附 + 身体高度需求（脚决定身体多低）
 11. ContactSample       逐脚支撑相、§13.6 滑移比、打滑/阻力比例
 12. ProbeOffsets        显示姿态 → 下一 tick 的趾/跟探针偏移与表面速度
```

与 [FramePipeline](../Architecture/FramePipeline.md) 的规范顺序一致：内核先写状态，动画读
同一 tick 的状态与上一 tick 的接触。把动画放在内核之前是旧 Demo 的历史顺序，融合档不再沿用。
输入层按规范 §11 分层：采集、去抖与相机参照系变换是宿主职责（L0–L1），归并与量化交给内核
`Locomotion::MergeInputSnapshot`（L4），意图用内核 `MotionIntent`（L2）。宿主只保留
「是否请求移动 / 是否处于急停」这类内核意图没有的移动状态标志；请求速度由意图的
`DesiredDir` × `DesiredSpeedMps` 给出，摇杆幅度折算进速率、方向保持单位向量。
上行白名单快照（§9.13）是支撑相判据的唯一来源：内核接触确认 + 快照相位共同决定
`Stance`，滑移统计、表面速度与推进门控都读它；求解层在下一 tick 的步进里读同一个槽位。
权威层（规范 §10）在参考实现里有两个 act：`locomotion`（优先级 Normal，`VMax = 目标速率`）与
`brake`（优先级 High，`VMax = 0`，只在 A↔D 这类非前后反向的急停保持段投入）。两个 act 的
`LinearOwner = ActId`，因此并存；`Arbitrate` 的全序把 brake 排在前面，本 tick 的请求速率取
全序最前授权的 `VMax`。W↔S 的前后反向是“按新方向发力”，不投 brake act。接触门控仍由接触
预算逐通道负责，所以两个 act 都用 `GateKind::Always`。



## 位移层

`Demo/App/AnimationLab/Lab/LabKernel.*` 是唯一接触内核的宿主侧模块：

| 步骤 | 实现 |
|---|---|
| 世界装配 | `SceneCollision` → `ReferenceWorld`（地面分区、盒体、三角面）+ **表面表**（SurfaceId → μ_s/μ_k/ρ） |
| 足部探针 | `Demo/Animation/FootProbeFit` 从蒙皮网格逐骨拟合趾/跟盒；`BuildDemoStandProbes` 装配 stand 组 |
| 支撑相 | 内核接触 + 帧标注 Support（连续方向层取 4 条片段加权后的相位）；`HasSupport` 只回答“脚下有什么面”，接地还要 `KernelContacted`。主动发力、表面速度与滑移/播放率统一用 authored `Stance`：摆动脚即使擦地也不推进、不拖拽 |
| 力拆分 | 平地：逐点 `T = min(F_req, μ_s·N)` 或 `μ_k·N`；`R = ρ·N`；`F_body = max(0, T−R)`；`F_slip = F_req−T`。上下坡（§9.4.1）：`n` = 身体支撑面法线，`t` = 水平意图在切平面的投影；伺服目标为沿坡速率，`a_t = a_servo + g·t_z`；请求先按 `0.98·μ_s·ΣN/m` 封顶；未发力接触的 `N_k` 份额转给支撑脚（封顶 4 倍）。换步间隙只给前馈、不推进 |
| 腿部制动 μ_b | 主动推进只能沿“合速度误差”方向发力，反向分量被 `μ_k·N` 卡住。`Intent.Braking` 或速度方向误差 >0.35 rad 时，按 `μ_b·N`（`BrakeCoefficient=0.70`）沿旧速度方向补一份强制冲量；上限是本 tick 能吃掉的速度与伺服所需减速度。走路与奔跑共用 |
| 相机转向 | **Lean 快速转向、不降速**：输入先被 `ResolveSteeringIntent` 解析成**状态意图** `Movement.Steering`（输入在视角坐标系下的世界方向 + 允许转速），控制帧/身体/方向层按 `RunCameraTurnRateRadPerSec`（2.5 rad/s）拧向视角，内核按同一份状态意图旋转水平速度（每 tick 转速上限取 `Steering.RateRadPerSec`），`Jog_Fwd_LeanL/R` 的倾角承接观感，支撑脚 pivot 按住承重脚（`--no-turn-pivot` 可关）。只在用户主动转视角时启用；键位换向仍用 `min(TurnDirectionTractionMps2/v, v/r_min)`（r_min 0.60 m） |
| 侧移发力 | 纯侧移的加速段与片段过渡期（含刚刹停的 0.30 s 释放窗口）只让主发力脚（左移左腿、右移右腿）承担推进；主发力脚由局部 wish 决定，不看片段相位 |
| 移动键换向 | W↔WA↔WD、S↔SA↔SD 同家族转向不做零请求急停；奔跑时方向层速率按 `a_turn/v` 限制（`MotionQuery.DirectionRateOverrideRadPerSec`，默认 3.5，即接触预算），5 m/s 下 90° 约 2.2 s，想更快只能刹车降速。`--stride-lock` 的锁速是非物理 A/B（浮空转向）；连续方向层 90° 换向扫过去（直切阈值 110°），跨家族大角度（W→A、WA→D）保留短急停但**不切 Walk**——身体带着前向冲量转过去，这才是“继续跑着切向” |
| 推进 | `a_req` 被 `a_body = F_body/m` 封顶；逐探针通道冲量施加在接触锚点，内核输出 `TActive=Σr×J`（5.4b） |
| 速度伺服 | 比例 + 死区（响应 0.18 s / 0.02 m/s）；请求速度 = `wish × GaitSpeed`（开环）。旧的“误差/dt + 档位上限”是 bang-bang，接触摩擦叠加后侧移身体速度每帧在 0.55↔0.62 m/s 之间翻 |
| 急停 | 反向输入（W↔S、A↔D）先进入零请求保持段：走路 0.10 s、奔跑 0.30 s；保持段**按动量续期**——速度仍 >1.5 m/s 且旧速度与新 wish 反向时逐 tick 续 0.05 s（固定 0.30 s 在 5.5 m/s 下只够刹掉约 2 m/s）。**只有掉头**（新旧 wish 夹角 >150°，冻结在 `BrakeHoldReverse`）与**奔跑入弯急转**（视角需求速度上限低于当前速度 80%）临时播 Walk（支撑相 55–70%）：`Sprint.BrakeWalk` 在查询里清掉 Run 标签、强制 Locomotion；掉头第一个 tick 取消过渡立即搜索，入弯则交给 0.35 s inertialization。90°–135° 的切向变向（W→A、WA→D）只走 0.30 s 短急停、继续播 Jog 直接转新方向，不切 Walk。每次反向都**重置**保持段，快速来回切换不会漏出推进帧 |
| 地面跟随 | **身体高度取支撑面，不取胶囊球面**（`DemoHostCharacterConfig::Ground`，默认关闭、融合档打开；`--no-ground-follow` 可 A/B）。① 包含层扫掠里**可站立面**（`n·up ≥ MaxSlopeCos`）与**能跨过去的低障碍**（命中点低于 `脚底 + 台阶高`，且沿法线往里 2 cm 向下探到的顶面可站立）不阻挡水平位移；② 水平扫掠之后从包含组下包络向上 `MaxStepHeight`、向下 `MaxStepHeight + 0.45 m` 探一次支撑面，把下包络**同帧**放到该面上（不低通、不限速），落差超出一级台阶算离地、交给重力（离地窗口按一 tick 的下落量，落地那一帧对齐）；吸附成立时沿支撑面法线吸收法向速度（`v ← v − min(0, v·n)·n`，§9.4.1），切向速度保留，并记录抬升功 `m·g·Δh`；探到踏面棱（法线不可站立）时保持接地，**什么都没探到**才判定离地。水平位移后还会从脚底上方 2 m 向下探一次：命中面是斜面且高于脚底一个台阶以上时，说明身体被放进了坡体内部，这一步的水平位移被拒绝并清掉水平速度（坡侧/坡下钻入的兜底，见 `GroundFollowBlocksRampFromBelow`）。身体因此是地形的**精确分段函数**：坡面连续、踏面离散；可见高度的连续由动画层显示根吸收（跨级整段同帧吸进根、按限速释放），脚由逐脚 IK 各自落位。地面跟随时内核 `Slide` 的盲抬步关掉（`MaxStepHeight = 0`），避免两条抬步路径互相打架。坡面高度因此逐 tick 跟着坡走（冲刺 32° 也不滞后）、台阶级级落定；陡坡 / 墙 / 高台照旧阻挡。机理与实测见 [grounding-and-slopes](../Research/grounding-and-slopes.md) |
| 竖直速度投影（关闭地面跟随时） | 胶囊是包含层形状，脚腾空时没有接触点承担体重；重力会把 Z 速度累计到 −4 m/s（位置被包含层压住，速度没有出口），落地首帧被动通道按 m·|v_n| 吸收这份假入射动量、摩擦锥 μ·J_n 随之放大，一帧吃掉 3–4 m/s 水平动量。胶囊贴地时用 `SetVelocity` 把竖直速度投到地面（规范 §9.4），真正离地/下台阶保留重力；单帧减速从 185 m/s² 回到 12–15 m/s² |
| 换向门控 | `Blocked` 只由真实水平碰撞（`ResolveHorizontalCollisions` 返回 true）驱动；融合档不走场景水平解算，不再把平地换向的动量投影当成撞墙。Blocked/headOnBlocked 只在速度 <0.20 m/s 时切 Idle，贴墙滑行仍播当前 Walk/Jog |
| 发力前摇 | 脚未进入 Support 时不发力；第一只脚一进入 Support 就按完整接触力分配，不再把第一次落脚乘成蓄力进度的一半。冲量只分给 `Stance` 探针，摆动脚不承担推进；真正上限是 `μ·N/m` |
| 输入缓冲 | 数字方向在控制帧去抖：按下换向立即采纳；松键候选稳定 40 ms；全松后 100 ms 土狼方向。纯动画子集保持裸输入 |
| 起步/换向 | 方向层没有通用推进前摇：首次起步与 45°/90° 换向当帧进入 Walk。旧版 0.08 s 前摇会让身体停住、腿在旧方向慢放，起步种植脚速度 1.29 m/s。奔跑与走路共用同一套 >90° 连续层 |
| 起跑 Enter | 蓄力期间只锁位移、不冻结动画；Idle 起步当帧钉到对应方向的 Enter 首帧（W 用 Jog_Enter、W+A/W+D 用 45° 版本），片段时间走到蓄力末尾那一帧开始加速。阶段进度按**当前选中的** Enter 片段闭合（对角是另外两条资产），提前一帧切 Loop 并立即搜索，末帧不再被钉住。纯侧移（A/D）与后退（S、A+S、D+S）没有 authored Enter，前向分量不足 0.55，直接进 8 向循环 |
| 制动动画 | 制动段保留当前片段；奔跑速度下任何减速意图（松 Shift、松键、反向）都临时播 Walk 以获得接触脚，保持段结束后按新 wish 发力。速度跌破 0.80 m/s 退 Walk、回到 0.50 m/s 再进 Run。5.53 m/s 实测：转行走 0.73 s / 3.33 m、转停止 0.83 s / 3.06 m、反向 0.78 s / 2.54 m，峰值减速度 1.2–1.5 g |
| Turn-in-Place | 速度 >1.80 m/s 且持续前向输入时，运行时按同一归一化相位把 `Jog_Fwd_LeanL/R` 混进 8 向姿态（0.08 s 响应、左右换向先压回 0）。权重取“身体偏航速率”与“转向需求（镜头角速度/视角差角 × 速度 ÷ a_turn）”的较大者：大速度下身体还没来得及转，Lean 已经按需求压下去。只用 WASD 换向时视角不变，权重为 0。支撑脚 pivot 在落地当 tick 就锚（权重 0.90、断裂 0.22 m），身体绕承重脚转 |
| 连按反向 | 走/跑都保持当前 Walk/Jog 与连续方向层，不切 Idle（切 Idle 会让连续层反复开关，实测单 tick 关节跳变 0.65 m）。方向过渡固定 1×，身体速度只由接触力改变，不再把播放率压到 0 |
| 大角度换向 | 连续方向层目标差 ≥90° 时直接切目标并起 0.18–0.35 s inertialization（不扫过中间八向），过渡按 authored 1× 播放；45° 仍走 Catmull-Rom |
| 腾空 | 主动冲量按当前接触预算的法向载荷门控；§13.6 只在有支撑脚的 tick 累计，跑步腾空不产生假滑移 |
| 逐腿力 | 各接触点按 `N_k` 份额算 `T_k/R_k/F_body,k`，`LabFootContact.BodyForceNewtons` 输出每腿净推进；5.4b 通道冲量按同一份额施加在接触锚点 |
| 目标速度 | 每个八向片段有自己的 `AuthoredSpeedMps`：Walk 用峰峰行程/周期（侧移 0.58、正向 1.07）；Run/Jog 有腾空相，用**支撑相鞋底速度中位数**（正向 ≈5.5、后向 ≈4.7、斜后 ≈3.6、侧移 ≈2.6/3.0 m/s）。输入方向在速度表里插值得到目标速度；侧移/斜向以正向为上限。零滑步要求支撑相身体速度等于鞋底后扫速度，峰峰公式对跑步会算成一半 |
| 脚相位 | 连续方向层显示的是 4 条片段加权的姿态，`MotionReport` 的 `FootPhase` 也按同一组 Catmull-Rom 权重混合，不再沿用主帧；内核 Stance、§13.6 分母与播放率对齐因此看的是同一只脚 |
| 播放率 | Walk：`bodySpeed / 本动作 GaitTarget`；Run/Jog 固定 authored 1×（平地与坡上巡航相同），坡上只把**起步段**按 `|v_h|/GaitTarget` 重定时（0.55–1.0×、smoothstep 0.75→1.00 回 1×）；连续方向层的主片段可能仍是 Walk_Fwd（authoring 1.07），宿主用 `MotionQuery.TimeScale = 主片段 authored / GaitTarget` 抵消。authored 速度按“2 × 峰峰值 / 周期”会被支撑占空比高估，`PlaybackAlign` 因此对所有 Walk 方向启用（0.80–1.35、支撑脚最大速度、3/s 低通）。**上下坡**：`PlaybackSpeedMps` 取实际水平速度，不取 `GaitSpeed`；身体被摩擦锥/重力前馈压慢时动画同步变慢，避免腿按平地步频在坡上滑。**Run/Jog：`MotionQuery.PlaybackRateOverride = 1.0`**，运行时跳过距离匹配与 `TimeScale`，始终 1× authored；加速/减速/制动只改位移，不改动画节拍。检测依据是当前片段 Jog/Run/RunEnter/RunExit/SprintEnter/SprintExit 或 Sprint 意图 |
| 表面速度 | 支撑相探针写**请求速度**（`RequestedVelocity`：含冲刺转向与加减速斜坡）；非支撑脚写身体速度（请求为 0 时写 0，让接触脚参与制动），因此脚还没踩实不会被传送带拖着走。跑步落地首帧也不会被静止地面刹停 |
| 查询/轨迹 | 用**意图速度**（`DesiredVelocity`）而不是身体速度或请求速度：预测要看玩家想去哪；低牵引地面上 MM 不会退回 Idle。WASD 直接换向目标固定、速度方向按 `PredictionTurnRateRadPerSec` 有界收敛（已对齐时是直线）。转视角时是**目标驱动曲线**：目标 = 状态意图 `Movement.Steering`（输入在视角坐标系下的方向，不是限速后的控制帧），速度方向从当前方向按可达转速收敛，**到达后沿瞄准方向直行**——"转 45° 后停手"的预测是短弧后直线，不会把当前转速外推成绕圈；可达转速 = max(速度方向实际转速、身体领先差角 × `PredictionLeadRatePerRadian`、Walk/低速时的身体转速)，按 `PredictionTurnRate` 限幅 |
| 脚锁 | 默认关闭；它把误差吸成腿拉伸（285 m/s²），不解决根因 |
| 滑移门禁 | §13.6：代码累计位移 / 支撑脚动画行程，每秒 ±5%；承重脚世界滑移单列诊断 |
| 协同对账 | 每 tick 把动画查询/报告经 `Bridge/MotionCoupling` 换成内核契约，`CouplingScheduler` 做 1 tick 闩锁与根残差对账：原地片段按**距离曲线**（只含水平）对账，RM 片段按根位移；姿态偏移写显示姿态根，`ReleaseFootLocks` 事件释放脚锁/pivot。`--trace-coupling` 打印同一份账本 |

支撑读数：Lab 把 `SupportProbeRangeRaw` 设为 0，由内核接触直接提供支撑点、法线、
材质与坡度判据（`Cbl/Host/Backend` 的 `MergeKernelSupportContact`）。这样每只脚只做
一次接触查询，不再额外向下扫掠；课程地形单 tick 从约 305 µs 降到约 100 µs（含几何粗筛）。

## 表面材质数据（AAA 对照）

AAA 的通行做法是**材质只存一个 ID/枚举，数值放在全局表**：

- [Source](https://developer.valvesoftware.com/wiki/Material_surface_properties)：材质写一个
  `surfaceprop` 字符串，`surfaceproperties.txt` 全局表给出摩擦、弹性、音效与命中特效；
- [UE](https://dev.epicgames.com/documentation/en-us/unreal-engine/physical-materials-reference-for-unreal-engine)：
  Physical Material 资产 + `EPhysicalSurface` 枚举（SurfaceType1..62），物理用摩擦标量，
  玩法/特效按 SurfaceType 查表；
- 本 Demo：场景材质只存 `SurfaceId`，`SceneCollision::FrictionOf / KineticFrictionOf /
  ResistanceOf` 是同一张全局表的三列。

| SurfaceId | 表面 | μ_s | μ_k | ρ |
|---|---|---|---|---|
| 0 | 沥青 | 0.90 | 0.72 | 0.00 |
| 1 | 湿草 | 0.55 | 0.44 | 0.03 |
| 2 | 沙地 | 0.40 | 0.32 | 0.15 |
| 3 | 冰面 | 0.12 | 0.10 | 0.00 |
| 4/5 | 结构/障碍 | 0.90 | 0.72 | 0.00 |

`μ_k = 0.8·μ_s` 是全局常量（冰面单列）；ρ 是“单位体重中被犁沟/粘着吃掉、不能推进身体”的
比例。雪/泥/粘胶行先在探针与文档里保留（ρ 0.36 / 0.53 / 0.15），场景分区还没画。

## 源码布局

~~~text
Demo/
├─ Kit/     共享宿主支撑（CBLDemoKit）：窗口 / GL 封装 / 渲染 / 场景 / 调试绘制 / 着色器
├─ Animation/  宿主侧动画适配（AnimationPlayer、MotionAdapter、FootProbeFit）
├─ Asset/      glTF 加载（GltfLoader、GltfAsset、SkinnedVertex）
├─ App/
│  ├─ Main.cpp        --mode 分发；默认融合档
│  ├─ Modes.h         各模式入口声明
│  ├─ AnimationLab/
│  │  ├─ Lab/         状态、指标、移动、动画、查询、内核位移、调参、探针、录制回放
│  │  └─ Visual/      窗口、渲染、命令行、资产加载、调试面板与交互循环
│  └─ PhysicsLab/     物理子集：Core（会话 + headless CLI）+ Visual
└─ Assets/   UAL1 / UAL2（CC0，只读）
~~~

包含根：

| 头文件类型 | 包含根 | 写法 |
|---|---|---|
| 发布库 | 仓库根 | `<Cbl/...>`、`<Animation/...>`、`<Bridge/...>` |
| 共享宿主支撑 | 仓库根 | `<Demo/Kit/...>`、`<Demo/Animation/...>`、`<Demo/Asset/...>` |
| 宿主适配器 | 仓库根 | `<Cbl/Host/Backend/...>`、`<Cbl/Host/Geometry/...>` |
| 可执行文件内部头 | `Demo/App`（目标私有） | `<AnimationLab/Lab/...>`、`<PhysicsLab/Core/...>` |

## 动画 Lab 分层

| 文件 | 职责 |
|---|---|
| `Lab/LabState.h` | `LabApp` / `LabSettings` / 移动与片段状态、`LabKernelState` |
| `Lab/LabInternal.h` | 核心步进与共享助手的内部声明 |
| `Lab/LabMovement.cpp` | 输入意图、位移权威分派（内核 / 输入积分）、出生点落地 |
| `Lab/LabKernel.*` | 内核位移：世界装配、足部探针、接地门控、材质摩擦、滑移测量 |
| `Lab/LabQuery.cpp` | `MotionQuery` 组装、内核支撑平面、轨迹预测、MM 逐 tick 推进 |
| `Lab/LabAnimation.cpp` | 动画集解析、面向控制；pivot 与双支撑副脚锚定只保留策略，锚点/渐变/IK 用 `Animation::FootAnchorLock`（同一原语） |
| `Lab/LabTick.cpp` | 移动/动画配置、连续层装配、唯一 `TickLab()` 入口 |
| `Lab/LabFootGrounding.*` | 接地适配：把 `SceneCollision` 竖直查询接进 `Animation/FootGrounding`；算法只有一份，Demo 不再自带实现 |
| `Lab/LabProbes*.cpp` | 无窗口探针；统一 `bool(LabApp&, const Options&)` 签名 |
| `Lab/LabProbesContact.cpp` | 融合位移门禁：接地门控、地形摩擦、脚滑 |
| `Lab/LabRecording.cpp` | 流式 CSV、回放与自检 |
| `Lab/LabTuning.*` | 逐片段逐腿发力覆盖表、连接性过滤、片段名；不依赖内核，单元测试单独编译 |
| `Lab/LabDebugControls.cpp` | 物理/非物理切换、材质摩擦表重写、启动默认恢复 |
| `Visual/LabDebugUi.*` | ImGui 面板：四页、双语、自绘图表、叠加层开关 |
| `Visual/AnimationLabMain.cpp` | 窗口/渲染/命令行/资产加载/交互循环/调试绘制 |

探针由 `RunAnimationLab` 里的一张 `{flag, entry, failureCode}` 表分发，新增探针只加一行。

## 调试面板

`LabDebugUi.*` 是渲染帧上的 ImGui 覆盖层，不属于 tick：它在 `TickLab` 之后读取
`LabApp::TickTiming`、`MotionReport` 与 `LabKernelState`，只写宿主侧的
`LabClipTuning`、`LabSettings` 和叠加层开关。默认配置下这些覆盖全部是恒等值，仿真与
未接面板时逐位一致；探针与 headless 路径不初始化 ImGui，也不付逐 tick 采样/绘制开销。

面板分为选项、动画、性能、物理与脚部四页；`Esc` 只收起不退出，`Ctrl+Q` 退出。逐片段
覆盖与快捷键的完整语义见 [DebugUi.md](DebugUi.md)。

## 构建选项

| 选项 | 默认 | 作用 |
|---|---|---|
| `CBL_BUILD_DEMO` | ON | 构建 `CBLDemo`（所有模式一起构建；模式不是构建开关） |
| `CBL_BUILD_PHYSICS_LAB` | ON | 构建 `CBL::PhysicsLabCore` |

## 测试注册

| 套件 | 内容 |
|---|---|
| `CBLDemoContactProbe` | `--contact-probe --scene full`：门控 + 摩擦 A/B + 滑移 |
| `CBLDemoContactProbeCourse` | `--contact-probe --scene course`：门控 + 滑移 |
| `CBLDemoFusedDirectionProbe` | `--direction-probe --scene flat`：八向滑移/膝抖/播放率对齐 |
| `CBLDemoFusedCameraTurnProbe` | `--camera-turn-probe --scene flat`：速度保持、支撑脚横向速度、pivot 与 Lean |
| `CBLDemoPredictionTrackProbe` | `--prediction-track-probe --scene flat`：前向预测与 0.2–1.2 s 实际位移一致 |
| `CBLAnimationLab*` | 动画子集探针（历史名字保留，命令改为 `CBLDemo --mode animation ...`） |
| `CBLDemoLabTuningTests` | 不开窗口/不加载资产：默认覆盖、重置、逐腿访问器与连接性过滤的纯宿主侧回归 |
| `CBLPhysicsLabTests` | 物理子集确定性回归 |

## 结构债

| 位置 | 现状 | 目标 |
|---|---|---|
| `App/AnimationLab/Lab/LabProbesLocomotion.cpp` | 约 3200 行，覆盖全部移动/转向探针 | 可按 walk/turn 再拆 |
| `Lab/LabKernel.cpp` | 世界装配与探针装配仍在本文件 | 抽到 `Demo/Animation` 供其它宿主复用 |
| `Demo/Assets` | 84 MB GLB 进 git | 走 LFS 或外部下载 + 校验 |
