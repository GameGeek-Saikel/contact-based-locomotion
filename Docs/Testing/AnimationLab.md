# 动画独立 Lab

## 定位

纯动画模式（`CBLDemo --mode animation`）是**经典 Motion Matching**展示 Lab：

- 加载 UAL1 角色资产，并在运行时把 `UAL2.glb` 的片段按节点名合并进同一骨架；
- 构建约 38 个片段的数据库（Sprint 片段不再加载），当前约 3621 帧；
- 57 维特征（39 基础 + 18 环境）、AABB/BruteForce 搜索、Inertialization、Foot Lock；
- 查询姿态与最终输出姿态分离，脚锁不再污染下一次搜索；
- 不做 LMM、不做生成式动作，不使用方向补丁资产；
- 链接 `CBL::Animation`，但不链接 `CBL::Kernel`、`CBL::HostBackend`、`CBL::MotionCoupling`；
- 保留角色显示、轨道相机，以及极简 WASD + C&S 移动壳；
- 场景三选一：平坦中性地面、集成场景，以及本 Lab 自己的**测试地形**；交互式启动默认打开测试地形（见下）。

本页描述的是**动画子集**（`--mode animation`）：位移走输入积分，不启动内核角色。
默认 Demo 是**融合档**：同一套动画 Lab 加 CBL 内核位移层（力驱动、表面表
μ_s/μ_k/ρ、§13.6 滑移门禁），见 [Demo.md](../Implementation/Demo.md) 与
[DemoArchitecture.md](../Implementation/DemoArchitecture.md)。融合档的验收探针是
`--contact-probe`（下文“融合位移门禁”）。

## 运行

默认打开可视化窗口，场景是**测试地形**（墙 / 台阶 / 坡 / 高台 / 窄梁）：

~~~cmd
Build\cbl.bat -Task run -Mode animation
~~~

headless 冒烟（不创建窗口）：

~~~cmd
Build\cbl.bat -Task run -Mode animation --headless --frames 10
~~~

指定模型或截图：

~~~cmd
Build\cbl.bat -Task run -Mode animation --model Demo/Assets/UniversalAnimationLibrary/UAL1.glb
Build\cbl.bat -Task run -Mode animation --frames 180 --hidden --screenshot animation-lab-idle.png
Build\cbl.bat -Task run -Mode animation --scene course
Build\cbl.bat -Task run -Mode animation --scene flat
~~~

交互式启动不带 `--scene` 时默认加载 `course`；`--scene flat` 回到中性平地，`--scene full`
打开集成场景。无窗口探针与 `--headless` 不套用这个默认值，仍按 flat 运行，门禁读数不变。

## 融合位移门禁（`--contact-probe`）

该探针只在融合档运行（默认入口，或 `--mode animation --contact`）。它走真实的 `TickLab()`
路径，不另写仿真：

~~~cmd
CBLDemo --contact-probe --scene full    # 门控 + 摩擦 A/B + 滑移
CBLDemo --contact-probe --scene course  # 门控 + 滑移（课程地形）
~~~

| 项 | 判据 |
|---|---|
| 支撑门控 | 内核确认的 `SupportedFootCount == 0` 时 `AppliedAccelMps2 == 0`；走路期间出现单脚支撑 tick |
| 地形摩擦 | 同一冲刺请求（12 m/s²）下，**净推进 a_body 严格递减**：沥青 > 湿草 > 沙地 > 冰面。探针同时把 `VelocityResponseSeconds` 设为 0（一 tick 追平），否则比例伺服会让请求加速度随速度误差衰减，量到的是控制算法而不是材质 μ |
| 脚滑 | §13.6：代码累计位移 / 支撑脚动画行程，每秒 ±5%；报告同时打印承重脚世界滑移 fws |
| 八向 | `--direction-probe`：每个方向的位移方向误差 < 15°、支撑脚已踩实接触点的世界滑移均值 < 0.42 m/s、关节步长 < 0.12 m、显示关节加速度 < 350 m/s²、片段切换/过渡为 0、§13.6 比值在 1±0.13；`plantDrift` 输出每次接触最低鞋底点的净漂移（前向/斜向 0.02–0.04 m，侧移 0.28–0.32 m，内容层诊断） |
| 停车 | 松键 90 tick 后水平速度 < 0.1 m/s，滑行 ≤ 1.2 m（一个收步步幅，不退化成永久滑行） |

当前实测（MSVC dev）：门控违例 0、a_body 7.06 / 4.02 / 1.67 / 0.98 m/s²、脚行程比 1.000
（0 个窗口报警）、停车滑行约 0.11 m、承重脚世界滑移均值 0.11 m/s（P95 0.77）、t_contact 0.12 s、
t_ramp 0.18 s。动画侧与 AnimLab 一致：8 向 `maxAngleError` 0.047、移动转身 `bodyVelAngle` 0.04、
快速反向 `pairError` 0.000。
各项输出前缀为 `CONTACT_GATE`、`CONTACT_GAIT`、`CONTACT_FRICTION`、`CONTACT_FRICTION_ORDER`、
`CONTACT_STOP`、`CONTACT_SLIP`，最终一行 `CONTACT_OK` / `CONTACT_FAIL`。`CONTACT_GAIT` 让角色
顶住场景墙（Full 的 z=-6 低墙 / 课程的 z=-14 墙）：身体速度被挡到 0 时步幅参考仍须
保持在 0.70 m/s 以上，否则就是步频被身体速度反推导致的贴墙迈步。

融合档另有 10 s 稳定行走门禁（`--mode animation --contact --steady`）：`smooth=1`、
`plantedFoot≈0.90`、`displayAccel≈214`（纯动画子集基线 151）。

A/B 证据（门禁不是空转）：

| 开关 | 结果 | 说明 |
|---|---|---|
| `--no-material-friction` | 四种地面 a_body 相同（8.37），`CONTACT_FAIL` | 表面表不进场时没有地形差异，说明力来自 μ_s/μ_k/ρ |
| `--foot-lock` | 代码/动画比 0.5% 但显示姿态加速度 288 m/s²、种植脚速度 3.8 m/s、夹紧 30 tick，`CONTACT_FAIL` | 脚锁把残差吸成腿的拉伸，不解决根因 |
| `--slip-governor` | 可把滑移压小，但目标速度被压到 0.55 倍 | 实验项，默认关闭 |
| `--mode animation --contact` | `CONTACT_OK` | 融合档可以从子集入口显式开启 |

已知边界：逐接触点 `J_k`/力矩（§5.4b）尚未实现，推腿转向不会涌现；奔跑速度仍是 Jog 的
2.81 m/s（左向 1.43）。Run/Jog 有意固定 1×，动画不再随线性速度变慢；`SPRINT_SLIP`
因此只作诊断（1× 的 authored 支撑脚行程大于 2.81 m/s 身体速度，世界滑移约 2.9 m/s）。
要消掉该残差需要资产重定向、落脚规划或逐脚锁定，不能靠播放率补偿。

## 可视化控制

| 输入 | 作用 |
|---|---|
| W / S | 相机相对前进 / 后退（默认 8 向连续混合） |
| Shift + W/A/S/D | 奔跑：优先 Run_Start/Loop/Stop，UAL 无 Run 时用 Jog 8 向（逐向校准：正向 2.81、左向 1.43 m/s）；有 Run/Jog 起止就播放，没有则用循环 + 加速斜坡；松 Shift 但仍移动直接回 Walk，松开全部移动键才播 Run Stop 并回 Idle；身体跟控制帧，8 向权重由速度相对身体决定 |
| A / D | 相机相对左移 / 右移（Shift 不改变侧移/后退档位） |
| 手柄左摇杆 | 连续方向 + 模拟速度；驱动 8 段 Walk 无级混合（支持任意角度） |
| 移动鼠标 | 锁定光标旋转视角 |
| 滚轮 | 缩放 |
| F9 | 强制 flush 当前自动 CSV、刷新 summary，并把 CSV 绝对路径复制到剪贴板 |
| F1 / F2 / F3 | 调试面板显示/隐藏、收起/展开、中英切换 |
| F4 / F5 | 恢复启动默认、接触驱动↔非物理位移 |
| F6 / F7 / F8 | 骨骼、MM 预测曲线、胶囊体预览 |
| Esc | **收起调试面板，不退出**（CSV 已实时落盘） |
| Ctrl+Q | 退出 Demo |

启动后默认打开调试面板，因此鼠标使用绝对模式：在 3D 视图里按住左/右键拖动才转视角，
面板区域不响应；`F1` 隐藏面板后回到相对鼠标模式，移动鼠标直接转视角。Shift 是**奔跑**：
UAL 的 8 个 Jog 循环手动绑定为 Run，使用连续 8 向混合；身体跟控制帧，速度方向相对身体
取 8 向权重。Jog 没有起止片段，因此没有 authored 起跑/收跑，只有循环 + 加速斜坡。Sprint
已从 Lab 的数据库/播放路径删除；没有跳跃、场景切换或暂停控件。

## 调试面板

面板与快捷键的完整说明见 [DebugUi.md](../Implementation/DebugUi.md)。交互运行默认打开，
`--screenshot` 默认隐藏（加 `--debug-ui` 强制显示）。四个页签：

- **选项**：骨骼/胶囊/脚部贴花/接地探针/MM 曲线等叠加层、物理开关、trace 开关。
- **动画**：只列运动图接入的片段；逐片段、逐腿调推进力（N）、前摇/后摇（s）、发力方向（deg）、制动 μ_b 与滑移门限；逐腿滑移读数/门限在动画页与物理逐脚表分开显示。参数直接写内核输入，不改动画数据；物理/非物理切换在选项页与 F5。
- **性能**：`TickTiming` 分段耗时、内核求解/位移、MM 搜索、自绘折线图。
- **物理与脚部**：摩擦锥/请求力账本/接触载荷/§13.6 门禁四项校验、滑移折线、逐脚接触与接地表。

## 输入录制与回放

- 可视化模式**从启动第一帧开始自动录制**，不再需要按 F9：CSV 逐 tick 写到 `Build/out/recordings/anim-lab-recording-<时间戳>.csv`，每 60 tick flush 一次；列包含 WASD + Shift、轨道相机角度/俯仰/距离/目标点、角色位置与朝向、速度与 wish、查询轨迹 6 个采样、当前片段、cost、blend。头部 `# automatic=1` 标记流式文件，`# continuous=0/1` 记录是否启用 8 段 Walk/Run 混合，`# move_turn_rate` / `# fast_turn_rate` 记录移动转向速率覆盖（0 = 默认分档）；`--replay` 会按这些值恢复。旧日志没有这些键，默认按单片段、默认分档回放。
- 同目录的 `<csv>.summary.txt` 每 2 s 自动刷新一次，退出时写 final：片段分布、Walk_Bwd 帧、带前进输入却选 Bwd 的帧、Turn 帧、换片段次数、移动/过渡帧、body/view 最大夹角。直接把这个 summary 或 CSV 发出来即可。
- 启动时控制台打印 `ANIM_RECORDING` / `ANIM_RECORDING_SUMMARY` 绝对路径；标题显示 `REC`。**F9 只是可选**：强制 flush、刷新 summary 并复制 CSV 路径；Ctrl+Q/关窗会写 final summary，CSV 在运行中已经落盘（杀进程也保留已写部分）。`--hidden` 的截图/自动测试不生成录制文件。
- `--replay PATH` 无窗口重放：按录制头里的资产与运行配置加载，恢复同一初始状态，逐 tick 设置相机与按键后调用真实 `TickLab()`。输出 `REPLAY_T`（换片段）、`REPLAY_MISMATCH`（片段不一致）、`REPLAY_SUMMARY`（tick/换片段/Walk_Bwd/Turn 帧数、最大 body-view 与 body-wish 夹角、末位置误差）和 `REPLAY_OK/FAIL`。日志含 MM 时还输出 `REPLAY_LEGS`（膝横向/源帧/踝扭转/连续层角）与 `REPLAY_GROUND` / `REPLAY_LAST_GROUND`（单脚竖直修正峰值、根偏移（当前恒 0）、最后 500 tick）；排查台阶折膝先看最后一行 `liftMax` 与 `bodyMax`。
- 重放要求 `mismatches=0`；满足即说明这份日志的输入、相机与状态足以逐帧复现现场。CSV 首部是 `#` 元数据，列名是第二行，纯文本可直接复制或作为附件发送。
- **跨行为版本**回放旧日志会 `REPLAY_FAIL`（片段/末位置不同），这是行为已改变，不代表日志损坏；同一构建内录制→回放必须 0 mismatch。
- `--record-selftest` 依次执行“脚本输入 → 落盘 → 解析 → 重放”，作为录制链路的 CTest 回归。

## 画面

- **奔跑**：Shift + 任意移动键进入 Run 状态。UAL 没有 Run 资产，8 个 `Jog_*_Loop` 是手动绑定的 Run 8 向循环；`Run_*` 若存在优先。Run/Jog 的起止片段存在时按 authored one-shot 播放；UAL 只有 Jog 循环、没有 Jog 起止，所以实际是 **Loop + 加速斜坡**。Sprint 已从 Lab 删除，不再作为回退。查询由宿主给出 `MotionQuery::RequiredClipTags` / `ExcludedClipTags` / `MaxCandidateFrameOffset`：Loop 要求 `Run|Loop` 或 `Jog|Loop`，不锁单片段；Run/Jog one-shot 用 `RunEnter/RunExit` + `LockSelection`。`MotionQueryFlagRun` 标记 Run 连续层，回 Walk 立即撤销；`MotionQueryFlagLockSelection` 只用于 one-shot。连续 Run 层用 8 个 Jog 循环做 Catmull-Rom，身体跟控制帧，速度方向相对身体取权重。Run 的速度方向用目标转弯半径 **0.35 m** 反算角速度（`ω = speed/0.35`，钳 4–9 rad/s）：2.8 m/s 约 8 rad/s，而不是旧固定 4 rad/s 的 0.70 m 半径。`--rm` 下 Run/Jog 改走输入积分并把帧速度改写为 2.8/0，Walk/Turn 仍消费根位移。
- 默认 Motion Matching + **原生 8 向 + 连续 Walk 混合**：搜索默认启用 UAL2 的 8 个原生方向 Walk（`Walk_Fwd`/`Fwd_L`/`L`/.../`Fwd_R`），主片段可以是原生对角；Walk 状态下的显示姿态再由这 8 段按局部速度方向插值，任意角度都有动画；方向段用 4 个相邻片段的周期性 Catmull-Rom，45° 锚点处位置与速度都连续（C1），360° 换向没有接缝。`--no-diagonal` 回退 4 cardinal 搜索，`--no-continuous` 回退单片段（纯原生 8 向硬切）；
- 前向预测参考 O3DE MotionMatching 的目标驱动曲线思路，按本项目的 `MotionQuery` 独立实现，未复制其源码；6 段轨迹覆盖 0.2–1.2 s，速度方向从当前方向按 `PredictionTurnRateRadPerSec`（2.5 rad/s）收向 wish，`MaxCurveAngleRadians=0` 关闭 O3DE 位置曲线；相机持续转视角时是**目标驱动曲线**：目标方向取**状态意图** `Movement.Steering`（移动层把输入解析成视角坐标系下的世界方向，内核的 Lean 转向与预测读同一份状态），速度方向按可达转速收敛到它，到达后沿瞄准方向直行；可达转速取三者较大者：速度方向的实际转速（0.20 s 低通）、“身体领先速度差角 × `PredictionLeadRatePerRadian`（2/s）”、以及 Walk/低速大角度时的身体转速，最后按 `PredictionTurnRate` 限幅；S 后撤仍保持直线。"转 45° 后停手"的预测是短弧后直线，不会把当前转速外推成绕圈。朝向特征用**控制帧**（按角色角速度跟随视角）。共享预测器在 `Animation/Trajectory.*`：圆 vs AABB 盒体 + 地形高度/法线回调；可行走坡让脚底与采样点跟坡面抬升，陡坡只保留沿坡缘分量，前缘探针按角色半径提前停。连续层不搜索时预测按 10 Hz 刷新，转身（`YawRate > 0.1 rad/s`）逐 tick 刷新，蓝色预测线不会以 6 帧为步长跳变；
- 切换默认使用 **inertialization**：target 从切换瞬间起全速播放，切换瞬间的显示姿态差作为偏移按 350 ms smoothstep 衰减（涉及 Turn 片段 200 ms、Idle→Walk 起步 180 ms）；旧 pose 取上一 tick 的 `FinalPose`，连续切换不跳变。`--crossfade` 可回退到旧的 350 ms source/target 双实例 crossfade 做 A/B；Lab 默认关闭通用脚锁与单脚 pivot 支撑锁；`--pivot-lock` 仅作为实验项；
- **连续方向层**：当前 Walk 片段的归一化相位采样 8 个方向循环，按局部速度方向取相邻两段，并用前后邻居做周期性 Catmull-Rom；段两端切线都是 `(next - previous) / 2`，45° 锚点 C1，360° 无接缝。Lab 覆盖运行时默认的 3 rad/s：`MaxDirectionRateRadPerSec=4.5`、`DirectionRateGain=0`、`MaxDirectionRateLimitRadPerSec=10`，让平滑方向紧跟加速度限速后的速度方向。键盘 W→WA→W→WD 实测平滑方向与速度方向最大夹角 0.185 rad、关节步长 0.071 m、无过渡重开。键盘相反键同时按住时以**最后按下**的一侧为准（D 仍按住时按 A 立即变 WA，不再经过 W）；W/S、A/D 反向导致速度过零时连续层保持上一方向、不退化成 Idle/搜索。连续 Walk 时跳过 Walk→Walk 搜索，保留入口片段作为相位/根参考；停步、转向仍走原搜索。`--no-continuous` 回到单片段 MM 做 A/B；`--continuous-probe` 以 15° 步进扫 360°，末尾再做 WD→WA 90° 与 W→S 135° 跳变；`--opposite-probe` 复现键盘对按与快速来回；`--keyboard-8way-probe` 复现 W→WA→W→WD 的键盘换键；
- 脚滑门禁不再依赖脚锁相位：脚锁关闭时按数据库 `FootPhase::Support` 采样，并要求至少一个稳定样本；报告同时打印最大/平均种植脚世界速度，门禁用平均值，避免 landing/toe-off 的单帧噪声；
- 搜索 10 Hz、改进阈值 0.82、冷却 21 tick（覆盖 350 ms 过渡）；方向项 `DirectionWeight=10` 防止纯侧移退化到斜向片段；移动中查询带 `MotionQueryFlagLocomotion`，Walk 候选限定 Walk；奔跑用宿主的 RequiredClipTags/ExcludedClipTags 覆盖；Loop 不锁单片段，one-shot 用 `MotionQueryFlagLockSelection` 跳过重复搜索；连续 Walk 时方向由 8 段混合覆盖，跳过 Walk→Walk 搜索，停步/转向查询仍照常搜索。昂贵的查询数据（环境代理、轨迹预测）只在 `MotionRuntime::MaySearchThisTick` 为真、10 Hz 刷新或转身时构建；连续 Walk/Run 不搜索时不再每 tick 重跑预测。课程地形 headless 单 tick 参考 **0.10 → 0.03 ms**；
- 站立转向分层（C）：**控制器站立时不写身体 yaw**（旧实现 2.5 rad/s 追相机，Idle 里整只脚在地面扫弧）。≤45° 只扭 spine/neck/head 看相机（骨盆/脚不动），头/腰 twist 限幅 45°；45°–133° 完整播 Turn90（终点约 92°）；>133° 完整播 Turn180（终点约 172°）：分档按“片段终点角最接近请求”。片段整段播完、不按剩余角截断，剩余角由头/腰承担；到末帧才回 Idle，之后仍有 >45° 剩余时冷却 0.2 s 再起一段。新请求/取消时 `CancelTransition`，否则 Idle 的 350 ms 帧切换过渡会把 0.25 s 请求窗口挡住（慢速拖拽相机时角色完全不动）。Turn 片段来自 `UAL1_RM`/`UAL2_RM`，pose 剥离 root yaw，运行时用 `RootYawDelta` 驱动角色 yaw；移动中不播 turn-in-place。
- 移动中不播 authored turn-in-place 片段（UAL 没有）：相机可自由绕角色旋转，但 WASD/朝向使用 `ControlYaw` 控制帧，站立时以 8 rad/s 跟随视角。**移动转向按朝向误差分两档**：≤20°（0.35 rad）走 `MovingTurnRateRadPerSec` 2.5 rad/s，相机微动不晃；≥60°（1.05 rad）走 `FastMovingTurnRateRadPerSec` 6.0 rad/s，甩视角 180° 约 0.47 s、当帧起步（旧版单一 2.5 rad/s 要 1.07 s 以上且先冻 0.15 s），中间 smoothstep 过渡；控制帧与身体用同一分档，档位按“视角到身体”的剩余角选择，避免两段串联的滞后。**速度仍直接向 wish 向量加减速**（不按角速度旋转）：W→S 输入当 tick 就请求新方向，接触脚先刹旧动量再推新方向（`Walk_Bwd`），W→A/D 直接侧移（`Walk_L/R`）。快速转身时另有两层：`MotionQuery.TimeScale` 按角速度加快步频（最多 +25%，支撑相更短），上身（spine/neck/head）按视角误差先导最多 15°，身体跟上后先导自然收回；站立大角度转身等待 Turn 片段搜索的 4–5 tick 里也用同一先导（`--turn-probe` 的 `upperStart` 实测 0 tick），不会全身定住。**控制帧冻结默认关闭**：相机只要在动，角色就连续转向——甩视角当帧起步，没有“先顿一下再转”的死时间。`--camera-freeze` 才打开检查模式：相机单 tick 角速度超过 `ControlFreezeRateRadPerSec`（默认 fast × 1.2 = 7.2 rad/s）时冻结 0.15 s，角色保持走向、相机绕角色观察。旧实现把 3 rad/s 写死成默认，而鼠标转 180° 的常用速度就在 3 rad/s 附近，正常转视角会一直触发冻结、角色看起来“不跟着转”。相机甩到角色正面时原始视角与身体的 `bv` 可以到 180°，但控制帧只要求角色做得到的角速度，不会触发 Walk_Bwd/抖动；
- 转向请求在起手时固定目标角，本次峰值角只用于 `Turn90` / `Turn180` 片段分类；片段一旦开播就整段播完，相机回摆不取消、不反向、也不重新起一段，剩余角交给头/腰（限幅 45°），仍有 >45° 剩余时冷却 0.2 s 后再起一段；只有无 WASD 输入时才允许 turn-in-place；
- 播放 Turn90/180 时角色 Yaw 按片段时长跟随（90° ≈ 0.79 rad/s，180° ≈ 1.88 rad/s），避免身体先转完、动画还在转；
- 角色朝向跟随视角（移动中经控制帧限速），WASD 相对控制帧移动；原始相机可以任意绕角色转到正面做检查，动画方向不会被相机甩动带偏；
- 水平移动使用极简 collide-and-slide（圆 vs AABB + 竖直三角面侧墙、低台阶跳过），垂直方向只做地面吸附（上台阶立即贴合、落差限速、陡于 45° 的上坡按墙阻挡，见[测试地形](#测试地形scene-course)）。三角形侧墙按**局部顶缘高度**判定：坡脚 0.1 m 的低侧缘可踩上，高于台阶高才按墙阻挡。实际水平位移连续 0.10 s 低于指令的 25% 时标记 `Blocked`，查询只允许 Idle；它兜住预测看不到的三角形墙与复杂转角，避免撞墙后原地播 Walk；
- **交互式默认场景是测试地形**（墙 / 低障碍 / 楼梯 / 坡 / 高台 / 窄梁，见[测试地形](#测试地形scene-course)）；`--scene flat` 回到 `TestScene::BuildFlat` 的中性平地，`--scene full` 打开集成模式共用的 `TestScene::Build()`（四材质带 / 台阶 / 斜坡 / 障碍盒）；探针与 headless 不套用这个默认值；
- 支撑面不再写死 `y=0/+Y`：每只脚从场景向下 trace，使用实际命中点、法线和材质摩擦；平地/台阶/斜坡共用同一条查询路径；
- 轨道相机的**注视点高度**做了平滑：0.10 s 半衰期 + 4 m/s 限速，楼梯/台阶/坡面的根高度阶跃不再直接带起画面；XZ 仍即时跟随。台阶 0.18 m 的相机单 tick 位移从 0.18 降到 0.020，1.2 m 落差单 tick ≤0.067；
- 窗口标题显示当前片段、WASD 掩码、`bv`（身体相对原始视角）、`cv`（控制帧相对原始视角）、`vb`（速度相对身体）、搜索 cost、过渡权重与 `REC` 指示；
- 默认绘制查询轨迹（青色）与选中候选轨迹（橙色）；预测被障碍物截断/贴墙的段画成红色，并在首次接触点加一根竖向标记；0.025–0.175 s 的 lead-in 积分点只连成线段、不再画箭头/十字，标记只落在等间隔的 0.2–1.2 s 查询采样上，角色脚边不会堆出一团预测点；预测数据按 10 Hz（转身逐 tick）刷新，探针只对 `LastPredictionFresh` 的位置量做断言；`--no-trajectory` 关闭；
- 不绘制骨架、支撑面、根路径或脚端锚点。


## 显示层接地（2026-11）

UAL 只有平地 Walk，没有台阶/斜坡专用片段。默认显示姿态在 MM 之后经过一层显示层接地
（算法在 `Animation/FootGrounding.*`，Demo 侧只用 `Lab/LabFootGrounding.*` 装接
`SceneCollision` 探针）。它只改最终显示姿态，不写查询、搜索、`MotionReport` 或运行时
脚锁状态；平地、台阶与坡面走**同一条**路径。

旧实现（“抬高某一项再修穿透”）在楼梯上的实测：支撑相有 58% 的帧悬空 >2 cm、35% 的帧
悬空 >5 cm，脚在每级踏面上方浮着；根在行走时恒为 0，不参与高度。原因是三处结构性缺陷：

1. 支撑面用“脚上方 1.6 m 起向下 3.6 m”的长射线取，站在台阶前缘时命中的是**上一级**踏面，
   于是把整只脚往上吸；
2. 只有一根“脚底中点”参考，脚掌滚动/跨在踏步棱上时中点与接触点不一致；
3. 胶囊跨级时中心瞬移 0.18 m，而负向修正被限到 5 cm，脚够不到下一级，只能悬空。

现在的顺序：

1. **逐点支撑探针**。每只脚探三个点：球部、跟部、脚底中点。探针起点在**脚底上方 0.24 m**
   （`ProbeUp`，一级台阶），向下 0.60 m：只接受脚踩得到的表面，脚上方的更高踏面与悬空
   平台不在窗口内。点的位置在踝局部空间由绑定姿势的鞋底平面求出——宿主没有跟骨（`Heel`
   回退成踝），把同一个 `SoleOffset` 直接加到球/踝关节会得到一高一低两个错误点，必须
   按刚体旋转到运行时。
2. **静止位移取三点最大**。脚是刚体：落到最低的“要求”上就会有别的点插进更高的面。取
   最大值等价于踩在能踩到的最高支撑面上；趾尖悬在下一级之外时，脚仍由脚跟所在的那一面
   支撑，根不会为了够趾尖整脚下沉。
3. **接触闩锁与冻结支撑平面**。运行时 `MotionReport` 的足相位来自所选帧，连续 8 向混合
   与惯性化过渡时与显示姿态不一致（实测摆动脚被标成支撑相），因此接触状态自己判：三个
   点里最大静止位移落在 `[-0.04, +0.05] m` 内即接触，离地要同时超过高度（0.25 m）、
   保持时间（0.08 s）且脚在**模型空间**没有上升（>0.3 m/s 视为抬脚，胶囊跨级时模型里不动）。
   接触期间把支撑平面钉在落脚那一面——没有水平脚锁时支撑脚会随身体在踏面上滑动，滑过
   踏步边缘后新测的支撑面会低一级，不冻结的话根每级台阶都要沉 0.18 m。平台只在“法线换
   方向”或“新测的支撑面更高”时重锚，脚沿坡面滑动不算。锚点取**决定静止位移的那只探针
   实际命中的支撑点**，不取脚参考点 `FootContactPoint`：脚掌俯仰时参考点会高出鞋底
   7–8 cm，用参考点当锚会把冻结平面悬在半空，走起来 `lift` 持续 8 cm、两只脚一起浮空。
4. **传送整层复位**。胶囊单 tick 位移超过 0.5 m（换分区、出生点、回放跳帧）时，接触闩锁、
   冻结平面、抬脚量与模型空间速度全部属于旧位置：整层清零。否则旧平面会给出“支撑面在
   脚上方 1 m”的假误差，脚被按住二十几帧抬不起来。
5. **显示根重基**。根取接触脚（以及静止跨级时的脚）里**最低**的那只向下重基，让最低脚够
   得着自己的支撑面，高脚由抬脚 IK 抬起；限幅 0.30 m。参与窗口分三档：连续行走只让离
   支撑面 6 cm 以内的脚参与（坡面上后脚随身体爬升会越离越远，它已经在离地）；同一层地面
   收紧到 1.5 cm——接触闩锁有 0.08 s 保持，刚离地的脚仍带“接触”标记，沿用 6 cm 会在
   每步起步把根拽下 3–4 cm；胶囊跨级的那一帧放宽到 0.30 m（两只脚都可能悬空一整个台阶）。
   向下直接生效（抵消胶囊跨级），向上按 1.6 m/s 回升（重心随另一只脚离地抬起）。
6. **同层地面不跟悬空脚**。平地上原地换重心时一只脚会抬起十几厘米，若把它当支撑脚，根
   会被拽下去、把另一只支撑脚压进地面（实测 13 cm）。判据是两脚**支撑面高度差 ≤3 cm**
   （同一层地面）时，连续行走中悬空 >1.5 cm 的脚不驱动根（胶囊跨级与静止跨级例外，按
   0.30 m 窗口参与）；台阶/坡面两脚支撑面本就分层，悬空的那只多半是腿长够不着，必须照样
   参与。
7. **整具姿态偏移兜底**。惯性化/脚锁可能让整具姿态相对代理高度偏几厘米（实测平地上停下
   后两脚一起低 7.8 cm）：这时两脚全都落在接触窗口之外，一个接触脚也判不出来，根没有可
   跟的脚，角色会整只悬在地面上方“走空气”。判据是**两脚都悬空 >2 cm 且在模型空间静止**
   （排除跑步的腾空帧），此时根按悬得最少的那只脚下沉。
8. **逐脚竖直 IK**。整只脚送到支撑面 + 6 mm，抬脚/落脚共用 3 m/s 限速；IK 被腿长夹紧时
   再补一次抬升。胶囊/显示根在本 tick 有竖向瞬移时，支撑脚的小修正**同帧生效**（不过低通
   也不限速），脚原地不动、由腿长吸收跨级。
9. 摆动脚前方 0.22 m 有更高台阶时提前抬脚到踏面 +3 cm（用脚自己的支撑平面预测前方高度，
   坡面不会误触发；站立跨级也不做，静止的脚应当踩在踏面上）；已经插进立面的脚（>5 cm）
   不算支撑脚，按正常限速抬出来，不会单帧弹到半空。
10. **坡面先转脚掌再判接触**。静止位移是按当前脚掌姿态测的：坡面上脚掌不转，趾/跟到坡面
   的距离一正一负（32° 坡可虚报 ±8 cm），接触闩锁与根都会追这个假误差。所以顺序是：
   转到支撑面朝向（支撑相完全贴合，摆动相保留 authored 脚踝）→ 重测 → 再判接触/重基。
   三个探针点法线一致（同一坡面）时按该法线转；**不一致**但跨度在一级台阶以内（坡脚、
   坡与平地的接缝）时按“趾/跟两个支撑点的连线”定朝向——否则脚会按最高那个支撑点整脚
   抬上去、坡面一侧悬空；高度差超过一级台阶（踏步棱）时不转。

默认开启，`--no-foot-grounding` 关闭做 A/B。`--foot-debug` 画脚底→目标、目标→支撑面
和支撑法线；`--trace-ground` 逐 tick 打印同样的数值（`root` / 每脚 `ph clr lift rest p flags`），
接地类问题先看这一行再谈观感；`--fixed-control-yaw <rad>` 只是把相机放到侧面观察楼梯的调试开关。

实测（`--terrain-probe --scene course`）：楼梯段支撑相平均残差 −1 mm、4% 的帧超过 4 cm、
最大悬空 87 mm / 最大穿透 108 mm（都发生在跨级那一两帧）；台阶段 1% 超过 4 cm；重基生效
的帧里可见高度单 tick 变化 4 mm；最弯的腿伸直比 0.67（门禁 ≥0.60，替代旧版 0.12 m 抬脚
上限的折膝保护）。坡面 12°/22°/32° 的脚掌朝向权重都是 1.00，超出 4 cm 的支撑相帧分别是
4%/10%/12%，最大穿透 80 mm（32° 坡后脚收步时腿长受限）；站在 32° 坡上的 Idle 两脚
`pitch=1.00`、残差 0 mm。平地移动根偏移在 ±2 cm 内，平地 90 帧 Idle 截图与关闭该层
**逐字节一致**（`sha256` 相同）。

这层**不是** authored 楼梯/坡面步态：没有根位移账本、没有支撑脚水平锁、没有踏面落脚规划。
台阶上仍可能出现摆动脚从立面里穿过去一两帧（平地 Walk 的摆动脚本来就从胶囊平面下方经过），
也没有脚掌在踏步棱上的俯仰；陡坡上后脚受腿长限制会有几厘米离地。真正的楼梯步态仍需
authored 片段或独立 foot placement，坡面则需要缩短步幅或逐脚落脚规划。

## 测试地形（--scene course）

`--scene course`（交互式启动的默认场景）是动画 Lab 自己的**地形测试场**。几何构建与探针断言共用
`Demo/Kit/Scene/TestCourse.{h,cpp}` 的同一份 `CourseLayout`：渲染几何、碰撞表示与探针的
期望高度/坡度都从这组数值派生，改地形时断言不会悄悄失配。分区沿 +X 排开并按 Z 分层，
互不重叠；每个入口有一块分区主色的 1.8 m 标记，出生点是中央的灰色起点台。

![动画 Lab 测试地形：墙、低障碍、楼梯、坡、高台与窄梁](../Assets/anim-course-overview.png)

![角色走上楼梯，逐脚支撑面落在不同台面上](../Assets/anim-course-stairs.png)

| 分区 | 地形 | 用途 | 探针门限 |
|---|---|---|---|
| `wall` | 12 m 长、2.4 m 高的墙 | 正面撞击、贴墙滑动 | 停在“墙面 − 半径”（±0.06 m）并回到 Idle；W+D 时 X 停住、Z 继续滑 > 2.5 m 且速度 > 0.6 m/s |
| `steps` | 0.15 / 0.25 / 0.45 m 三块低障碍 | 台阶高抬脚、限高阻挡 | 峰值 0.25 m（±0.02）；0.45 m 一块停在“前脸 − 半径”（±0.08 m） |
| `stairs` | 6 级上行（0.18 抬升 / 0.35 进深）→ 1.5 m 平台 → 6 级下行 | 上下台阶、逐脚不同台面、跨级 Idle | 峰值 1.08 m（±0.03）；下行回到地面；两脚支撑高差 > 0.08 m；跨级 Idle 无穿模 |
| `slope12` / `slope22` / `slope32` | 屋脊形坡，上升、下降段各 3 m | 坡面支撑法线、接地重基、低侧缘进入 | 峰值 = 3·tanθ（±0.08 m）；支撑法线 y = cosθ（±0.06）；下坡回到地面；坡脚低侧缘可踩上 |
| `slope50` | 50° 对照坡，上升、下降段各 2 m | 不可行走坡度 | 停在坡脚（≤ 坡起点 + 0.12 m）且不抬升（峰值 < 0.10 m） |
| `platform` | 1.2 m 高台 + 6 级上台阶 | 上台、走出落差 | 峰值 1.20 m（±0.03）；走出台沿后回到地面 |
| `beam` | 0.34 m 宽、0.25 m 高的窄梁 | 窄支撑、脚中心离开梁面 | 梁高 0.25 m；至少 2 s 保持在梁上 |

移动壳在地形上的行为由两处决定，二者都只服务移动、不参与动画评分：

- 渲染与碰撞由同一组参数成对写入（`AddSolidBox` / `AddRampAt` + 三角面碰撞），脚部射线
  命中的就是看到的表面；坡的上行面比下行面暗一档，俯视时能看出屋脊。
- `ResolveHorizontalCollisions`：圆 vs AABB 的 collide-and-slide。盒体顶面不高于“脚底 + 台阶高”
  时视为可上台阶，否则按墙推开并消掉法向速度。坡体侧墙是竖直三角形：按与角色水平位置对应的
  **局部顶缘高度**判定，低侧缘是台阶、高侧缘才是墙；用整块大三角形的最高点会把坡脚 0.1 m
  的侧缘误判成 1.2 m 的墙。
- `StickToGround`：向上立即贴合台阶面，向下按 `MaxFallSpeedMps` 限速下降（1.2 m 台沿
  不会一帧吸到地面）；支撑面法线陡于 `MaxWalkableSlopeCos`（默认 cos 45°，与内核
  `MaxSlopeCosRaw` 同口径）时只消掉“往上坡走”的水平分量，角色停在坡脚，侧向仍可沿坡缘移动。
- `UpdateMovementBlocked`：每 tick 比较指令水平位移与实际水平位移；连续 0.10 s 实际低于
  指令的 25% 即 `Blocked`，`BuildMotionQuery` 把查询切成 Idle-only，离开阻挡后立即取消
  过渡并重新搜索。它只影响动画查询，不改变 collide-and-slide 的切向滑动。

~~~cmd
Build\cbl.bat -Task run -Mode animation --scene course
Build\cbl.bat -Task run -Mode animation --scene course --spawn 4,0 --cam-yaw 3.14159
~~~

`--spawn X,Z` 落位时向下投射一条射线把脚底贴到地形表面（默认 `0,0`），因此可以直接
落在楼梯平台或高台上；配合 `--cam-yaw / --cam-pitch / --cam-distance` 逐分区做人工检查。

### 地形探针

`--terrain-probe` 无窗口跑完整套地形：每个分区从 `CourseLayout` 的锚点进入，按住 W
（墙的滑动用例再按 D）走固定 tick，然后按布局里的高度、坡度与阻挡距离断言实际位移。
它走的是真实 `TickLab()`，与可视化用的是同一条移动 + 动画路径。

~~~cmd
Build\cbl.bat -Task run -Mode animation --terrain-probe
~~~

逐分区打印 `TERRAIN ... PASS/FAIL`，末尾 `TERRAIN_PROBE OK|FAIL`。不接受
`--rm`：门禁按“输入积分”的固定 tick 位移标定，而 RM 路径的位置由片段根位移驱动。
除分区的直行用例外，探针还覆盖坡脚低侧缘进入（`slopeSideLow`）与只由竖直三角形组成的墙
（`blockedWall`，预测障碍列表里没有该墙，专门验证实际位移 `Blocked` 兜底）。

融合档另有 `--fused-terrain-probe`（同场景、同 `TickLab()`）：位移层看身体走不走得动（坡面
高度跟坡面、单 tick 抬升等于理想坡升、台阶能上能下、陡坡与墙仍被挡住），**脚部**看逐档
`stanceFloat` / `soleGap` / `solePen` / `footStep` / `jumps`，另加本轮新增的
`stepAll`（任意相位脚位单帧）与 `alignStep`（脚掌朝向单帧转角）。坡面每档 7 条路径：
`walk` / `walkDown` / `sprint` / `edge` / `strafeR`（只按 D 横着上坡）/ `strafeDown`
（只按 A 横着下坡）/ `cross`（从坡底外的平地起步、只按 D 一路跨过坡底与屋脊）——**横移与
跨坡现在是硬门禁**（旧实现把它们记成 KNOWN_FAIL，且 `cross` 的锚点接错、根本没走到屋脊）。
断言与实测见 [Research/grounding-and-slopes.md](../Research/grounding-and-slopes.md)。

## 参数

| 参数 | 作用 |
|---|---|
| `--contact` / `--no-contact` | 开 / 关内核位移（等价于融合档 / 动画子集）；`--mode animation` 默认关 |
| `--contact-probe` | 融合位移门禁（支撑相门控、材质摩擦、驱动脚滑移、停车）；见上文 |
| `--direction-probe` | 方向性融合位移门禁：W/A/S/D 与四个斜向逐向检查位移方向、支撑脚世界滑移、关节步长/加速度、切换/过渡、§13.6 比值与播放率对齐（`--scene flat`） |
| `--quick-stop-probe` | 反向急停：A 走稳 → D，检查制动保持段内不产生新方向速度、方向层在刹停后才转；换向后保持 Walk、Idle 0、方向过渡固定 1×、关节步长 <0.12 m；`--no-reverse-brake` 跑对照 |
| `--stride-authority` | 已移除；Run/Jog 非侧移固定由支撑脚步幅驱动 |
| `--per-foot-surface` | 逐探针把 `-FootModelVelocity` 写入表面速度；默认开启（双支撑稳定段，速度 >0.55，非刹车/过渡） |
| `--no-reverse-brake` | 关闭反向输入的急停保持段（对照用） |
| `--input-buffer-probe` | 输入缓冲：WA→S 的松键噪声（W 过渡）、全松土狼时间、A→D 的直接换向与方向层直切 |
| `--jitter-probe` | 快速 A/D 来回：腿来不及发力时身体不应有净位移；连按必须保持 Walk、Idle 0、制动段播放率线性降到 0、无单 tick 跳变；走稳后快速反向的动量应被制动吃掉；奔跑 A/D 连按的滑行上界 2.6 m（第一次 W→A 是保留 Jog 的 90° 切向，不再先刹成 Walk）；另覆盖平地无碰撞清 Blocked、真实碰撞 0.10 s 才置 Blocked，以及 2.0 m/s 不切 Idle、0.10 m/s 才切 Idle |
| `--enter-probe` | Idle 起步：W / W+A / W+D 播 Enter（蓄力期间身体位移 <0.10 m、片段从首 tick 推进、蓄力结束那一帧才起步、Enter 末帧不滞留、Loop 交接无停帧）；A / D / S 没有 authored Enter，当帧进 8 向循环 |
| `--key-brake-probe` | 只用移动键换向：走路 A→D 峰值减速度 ≥0.85 g、W→S ≥0.90 g，奔跑 W→S ≥1.20 g 并在 60 tick 内停住；切向 W→A 不得带着旧动量横滑；驱动脚滑移有上限；另含奔跑转行走（松 Shift，12–110 tick 回到步行档）、起步途中松 Shift（run_walk_early：减速段速度不得高于释放瞬间 +0.05 m/s）与奔跑转停止（松键，12–140 tick 停住），所有场景单 tick 速度跳变 <30 m/s² |
| `--camera-turn-probe` | 按住方向转视角（4/10 rad/s）：身体-速度稳态夹角 ≤0.51 rad、驱动脚世界滑移 P95 ≤1.30 m/s、Lean 权重 ≥0.20、速度保持在刹速下限以上 |
| `--brake-foot-probe` | 制动收尾（奔跑停步/相机转向、走路停步、A→D）：显示姿态关节加速度不得明显高于运行时动画、单帧姿态步长 <0.22 m × max(1, 播放率/2.45)（Walk 制动步态按身体速度重定时，4× 的摆动脚本来就快）、种植脚速度 <1.40 m/s、副脚锚点拉伸有界 |
| `--side-drive-probe` | 侧移奔跑的发力对齐：Idle 起步、不同停止相位的再起跑、以及 A↔D 反向之后，推进 tick 必须 ≥98% 落在主发力脚（左移左腿、右移右腿）的支撑相，双支撑时主发力脚的载荷份额 ≥90% |
| `--run-steer-probe` | 奔跑中换向：W→WA、W→WD、WA→WD 切向期间不出现 Idle/Enter/Walk 片段、最低速 >1.60 m/s，切换 tick 都有活动过渡；**全程 1× 播放率（0.95–1.05，含斜向目标速度低于身体速度的帧）**；WA→D（135°）必须保留 Jog（walk tick=0、片段切换=0），W→A 允许短急停但同样不切 Walk；WA→A 只要求直接 MM 过渡 |
| `--hardcut-probe` | 片段切换硬切：六个方向各 6 次 Idle 起步 + 一段 Idle→Walk→Run→Walk→Idle→侧移→反向→停的生命周期，每次片段切换都必须有活动过渡，躯干单帧步长 <0.10 m（运行时与显示姿态都量） |
| `--fused-terrain-probe` | 融合档地形门禁（位移层 + 脚部口径，与 `--terrain-probe` 的显示层接地互补；坡面 7 条路径含横移与屋脊横穿，全部硬门禁）。坡按**走路 1.07 与冲刺 5.5 m/s 两档**各跑一遍：单 tick 抬升必须 = 理想坡升（高度极限环回归）、**可见高度**（身体 + 显示根）单 tick ≤ 2.5× 理想坡升 + 8 mm、全程吸附；水平进度按**沿坡速率**验收：上坡 ≥ `0.90·flat·cosθ`、≤ `1.20·flat·cosθ`（走路），下坡 ≤ `1.30·flat`；冲刺 110 tick 是加速瞬态，上坡只要求 ≥ `0.55·flat·cosθ`；坡上 `PlaybackSpeedMps` 还必须跟**实际水平速度**（walk 档均值 < `0.99×沿坡目标`，否则腿按平地步频在坡上滑）；冲刺 32° 坡是"身体低通滞后、沉进坡面、被包含层弹回"的回归（修复前 0.16 m 抖动）。0.18 m 楼梯上到 1.08 m、**身体**单 tick ≤ 4 cm、可见高度 ≤ 4 cm（26.7 mm）、支撑脚残差 ≤ 6 cm、支撑腿伸直比 ≥ 0.55；下楼梯逐级落、可见 ≤ 4 cm；冲刺上/下楼梯可见 ≤ 7 cm（物理下界 4.7 cm）；冲刺撞 0.45 m 障碍挡在面 − 半径、身体不起坡；0.20 m 高台台阶上到 1.20 m；50° 对照坡与墙照旧阻挡。`FUSED_TRACE` 里 `root` 一列是显示根偏移，`[-0.180, +0.000]` 就是"一级整进整出" |
| `--no-ground-follow` | A/B：关掉身体地面跟随，退回"胶囊底部球面决定身体高度"（坡上悬空 5.4 cm + 高度极限环、台阶被踢面棱挤住） |
| `--vertical-snap` | A/B：接地只清竖直速度（旧口径），不做沿支撑面法线的支撑冲量。默认口径上/下坡同一套法向约束（`v ← v − min(0, v·n)·n`），切向保留；切平面驱动与坡度前馈见 `LabKernel`（规范 §9.4.1） |
| `--no-contact-gating` / `--no-material-friction` / `--slip-governor` / `--foot-lock` | 融合档 A/B 开关 |
| `--secondary-foot-lock` / `--no-turn-pivot` | 显示层脚部锚定 A/B：双支撑副脚锚点（默认关）、移动相机转向的支撑脚 pivot 锁（默认开） |
| `--trace-contact` | 逐 tick 打印接触、牵引预算、请求/实际加速度、滑移与内核步耗时 |
| `--model PATH` | 指定主 glTF/GLB 资产；默认 UAL1.glb，仍会合并默认 UAL2 supplement |
| `--supplement PATH` | 指定 UAL2 补充资产；默认按 `--rm` 选 UAL2.glb / UAL2_RM.glb |
| `--no-supplement` | 不合并补充资产；自定义骨架或只想用单资产时使用 |
| `--headless` | 不创建窗口，用固定步长驱动 `TickLab()`，打印 `ANIM_HEADLESS` / `HEADLESS_OK` |
| `--frames N` | headless 帧数；可视化模式下为自动退出前的渲染帧数 |
| `--hidden` | 创建隐藏窗口，用于离屏截图 |
| `--no-trajectory` | 启动时关闭查询/候选轨迹绘制（面板里仍可再打开） |
| `--debug-ui` / `--no-debug-ui` | 强制显示/隐藏调试面板；交互默认显示，`--screenshot` 默认隐藏 |
| `--debug-page options\|animation\|performance\|physics` | 启动页签 |
| `--debug-language zh\|en` | 启动语言 |
| `--debug-collapsed` | 启动时收起面板 |
| `--foot-debug` | 启动时打开脚部接地调试叠加（等价于面板里的“接地调试箭头”） |
| `--no-foot-grounding` | 关闭显示层接地（支撑探针 / 根重基 / 逐脚 IK，默认开启） |
| `--foot-debug` | 绘制脚底→抬脚目标、目标→支撑面与支撑法线 |
| `--fixed-control-yaw RAD` | 调试：固定控制帧偏航，便于把相机放到侧面观察楼梯脚部 |
| `--monkey` | 无窗口猴子测试：模拟 WASD + 相机转向，覆盖 Idle、4 个 cardinal Walk、四种 Turn |
| `--steady` | 无窗口稳定行走 10 s + 停步 3 s，输出 `maxJointStep`、种植脚平均/最大速度、夹紧数并做质量门禁 |
| `--stop-probe` | 停步探针：满速行走后松键，播放率随速度线性下降，速度 <0.20 m/s 才切 Idle；关节步长 <0.12 m，不出现站立 Idle 滑行 |
| `--start-probe` | 起步探针：Idle 按 W，验证 Walk 首次选中 tick、选中前身体位移、起步段种植脚速度；融合档还验证首次 Stance 前主动加速度为 0 |
| `--transition-probe` | 过渡探针：交替 W/A/D，比较过渡期与稳态的踝/膝速度、关节步长 |
| `--run-probe` / `--sprint-probe` | 奔跑探针（内部名称保留 Sprint）：W 走稳 → Shift+W / Shift+A 进 Run 8 向连续层，检查脚/膝几何与身体控制误差 → 松 Shift 回 Walk → 重新奔跑后全停；有 Run/Jog 起止时检查 one-shot，没有时检查 Loop+斜坡；MM 与 `--rm` 都走真实 `TickLab()` |
| `--fore-aft-probe` | 前后/左右切换探针：W→S 输入当 tick 按新方向发力并切 `Walk_Bwd`、W→A 直接侧移（Walk_L），身体不转、路径不扫圆；W→S 过渡播放率 1.00 且接触脚有反向力 |
| `--crossfade` | 过渡回退到旧 source/target 双实例 crossfade；与默认 inertialization 做 A/B |
| `--auto-walk` | 可视化模式自动按住 W，用于走路截图/人工检查 |
| `--auto-sprint` | 可视化模式自动按住 W+Shift，用于奔跑（Run/Jog）截图与人工检查；内部名称保留 |
| `--cost-probe` | 打印纯左移查询下各 Walk 片段的代价与轨迹特征，诊断方向特征 |
| `--diagonal` | 原生 8 向 Walk 搜索（默认开启）；连续混合层始终使用 8 段 |
| `--no-diagonal` | 回退 4 cardinal 搜索做 A/B；连续层仍使用 8 段，但入口主片段只从 cardinal 里选 |
| `--rm` | 使用 UAL1_RM/UAL2_RM。运行时剥离姿势水平根位移，Lab 消费 `RootDelta` 移动角色；Run/Jog 例外，改走输入积分并把 Jog 帧速度改写为 2.8/0 |
| `--no-rm-turn` | 诊断选项：跳过 RM Turn 合并，验证非 RM Turn 的控制器补角回退 |
| `--scene flat\|full\|course` | 平地 / 集成模式共用的完整测试场景 / 动画 Lab 地形测试场；交互式默认 course，headless 与探针默认 flat |
| `--terrain-probe` | 无窗口地形探针：逐分区驱动 `TickLab()` 并按 `CourseLayout` 断言；未给 `--scene` 时自动用 course |
| `--prediction-probe` | 无窗口预测探针：开阔地 1.2 s 可视距离、墙面零穿透、贴墙滑动、0.45 m 台阶阻挡、50°/12° 斜坡截断/跟随、坡体侧面阻挡、W→A 有界短弧（曲率 0.10–0.80 rad） |
| `--direction-prediction-probe` | 变向预测：WASD 换向后预测跨度 <0.05 rad（速度已对齐时直线）；按住 W 以 2 rad/s 转视角跨距 >0.30 rad；10 rad/s 快甩跨距被限幅 <3.2 rad，不再外推成回环 |
| `--prediction-track-probe` | 预测一致性（转视角后**停手**，模拟"转 45° 就停"）：walk/run 直线与转视角的 0.2–1.2 s 预测点与实际位置偏差 <0.30 m（5 个场景），4 rad/s 快甩 0.21 m |
| `--spawn X,Z` | 起始水平位置，落位时向下贴地；默认 `0,0` |
| `--cam-yaw` / `--cam-pitch` / `--cam-distance` | 起始轨道相机（方位 / 高度角，弧度；距离，米）；默认 `3.0 / 0.28 / 5.5` |
| `--move-turn-rate RAD` | 移动中小角度修正的转向速率；默认 2.5 rad/s |
| `--fast-turn-rate RAD` | 移动中大角度转身的转向速率；默认 6.0 rad/s（`--camera-freeze` 的冻结阈值 = 该值 × 1.2） |
| `--auto-move-turn` | 可视化自动演示：按住 W 并以 4 rad/s 转相机，用于人工检查移动转向 |
| `--spin` | 快速点按 WASD + 相机跳转的腿部几何诊断（打印 kneeLateral / 稳态 legRatio / 过渡 legRatio 峰值 / ankleTwist；稳态 legRatio > 0.9995、膝横向 > 0.12 m 或踝扭转 > 1.2 rad 返回失败） |
| `--turn-probe` | 站立转向探针：30°/45° 身体 yaw=0、只扭上半身、支撑脚滑移 <0.12 m/s；60°–180° 必须播完整 RM Turn 且“身体+头/腰 = 相机角”误差 ≤7°、twist ≤47°；所有角度身体水平漂移 <0.20 m；慢速拖拽相机（30°/120°/180°）同样有门禁；另验证 180° 中途收回到 45° 的重定向能停住；`--no-rm-turn` 验证非 RM fallback（控制器按片段速率补角，片尾混回 Idle，脚部滑移门禁放宽）；同时打印 kneeAccel / reversals / lockChanges / pivotSpeed / pivotKnee |
| `--turn-move-probe` | 移动转向探针：W 保持移动，tick 90 把相机甩 180°，门禁为起步 ≤ 2 tick（无死时间；`--camera-freeze` 检查模式下豁免）、maxYawRate ≤ 快速档（6 rad/s）、153° 响应 ≤ 54 tick、身体/速度夹角 < 0.60 rad、上身先导 > 0.10 rad、步频加成 > 1.05、连续层全程激活、移动中输入不选 Turn 片段 |
| `--reverse-probe` | 反向视角探针：移动中把相机瞬转 180°、每 0.5 s 甩相机或连续绕转，覆盖 W/A/D/W+A/W+D；门禁为除 S（真后退）外不得选中 Walk_Bwd，且 W/A/D 必须选到对应 cardinal Walk |
| `--camera-spin-probe` | 按住 W 以 10 rad/s（高于快速档 6 rad/s）连续转视角 0.5 s，跑 Walk/Run × 连续/冻结：连续模式起步 ≤ 2 tick、转向速率 > 3 rad/s、无反向步态、停手后收敛；Run 还要求 body/velocity < 0.60 rad、前进 > 0.80 m；冻结模式走向漂移 < 0.30 rad、停手后收敛 |
| `--continuous-probe` | 模拟手柄左摇杆以 15° 步进扫 360°，并做 WD→WA 90°、W→S 135° 跳变：检查 8 段 Walk 混合连续扫过、速度方向跟随、关节步长不尖峰（纯动画子集 <0.13 m、融合档 <0.14 m） |
| `--opposite-probe` | 键盘对按探针：D 按住时按 A 应直接变 WA；W/S、A/D 快速来回时速度过零但主片段保持 Walk |
| `--keyboard-8way-probe` | 键盘 8 向换键探针：W→WA→W→WD，检查连续层全程激活、方向紧跟速度、无过渡重开；`KEYBOARD8_OK/FAIL` |
| `--native-8-probe` | 关闭连续层，8 个方向分别验证是否选中 8 个原生 Walk 片段 |
| `--no-continuous` | 回到单片段 Motion Matching 做 A/B；默认是 8 向连续混合 |
| `--camera-freeze` | 检查模式：相机比角色快转时冻结控制帧 0.15 s，角色保持走向、相机绕角色观察；默认关闭 |
| `--camera-follow-probe` | 无窗口相机竖直平滑探针：台阶 0.18 m / 平台落差 1.2 m，断言单 tick 位移、0.5 s 残余与过冲 |
| `--replay PATH` | 无窗口重放自动录制/CSV；逐 tick 比对片段并要求 0 mismatch |
| `--record-selftest` | 录制/回放自检：脚本输入落盘后重新解析重放 |
| `--pivot-lock` | 实验：站立 Turn 单脚 pivot 软锁；默认关闭，大角度可能拉弯膝/踝 |
| `--no-pivot-lock` | 显式关闭 pivot 锁（默认状态） |
| `--auto-spin` | 可视化自动快速点按 + 转圈，用于人工检查腿型/转身 |
| `--seed N` | 猴子测试 seed，改变方向块顺序 |
| `--fixed-dt N` | 固定动画步长，默认 1/60 秒 |
| `--screenshot PATH` | 可视化模式退出前截图；不能与 `--headless` 同时使用 |

headless 输出示例：

~~~text
ANIM_HEADLESS mode=mm frames=10 clip=Walk_Fwd_Loop time=0.018 pos=(0.09,0.00,-0.01) yaw=1.71 distance=0.092 mmReady=1 evaluated=95 tickUs=18.7
HEADLESS_OK
~~~

`--headless` 会按住 W 驱动真实 `TickLab()`；MM 模式下要求数据库 ready、至少搜索过一次、并产生位移；数据库失败时返回非 0。`tickUs` 是进程内 `TickLab` 平均耗时，不含资产加载与渲染。

## 资产边界

- `UAL1.glb`、`UAL2.glb` 保持只读；UAL2 片段只在内存中合并，不写回资产；
- Walk 与 Turn180 来自 UAL2，Turn90 来自 UAL1；默认只用 body-forward 的 cardinal Walk；Turn90/180 的 RM 版本从 `UAL1_RM`/`UAL2_RM` 合并并剥离 root yaw；
- 不再存在 `AIAnimationLibrary` 方向补丁，也不再有 `bake-anim-supplement.cmd` / `extract_ual2_walk.py`；
- 后续需要方向动作时，应直接使用 UAL1/UAL2 现有片段，或另行设计资产流程，不在本 Lab 内生成补丁。

## 测试

~~~cmd
ctest --test-dir Build/out/dev -R CBLAnimationLab --output-on-failure   # 测试名保留历史命名，实际运行 CBLDemo --mode animation
~~~

CTest 的动画子集用例都跑真实 `TickLab()`；融合位移另有
`CBLDemoContactProbe` / `CBLDemoContactProbeCourse` 两条门禁（见上）：

- `CBLAnimationLabHeadlessSmoke`：`--headless --frames 10`，验证 UAL1/UAL2 加载、MM 数据库、搜索与实际位移；
- `CBLAnimationLabHeadlessFullScene`：`--headless --frames 60 --scene full`，验证完整场景与支撑面 trace；
- `CBLAnimationLabHeadlessCourse`：`--headless --frames 60 --scene course`，验证地形测试场加载与推进；
- `CBLAnimationLabTerrainProbe`：`--terrain-probe --scene course`，逐分区校验墙、低障碍、楼梯、坡、高台与窄梁的位移、支撑面与坡度门限；
- `CBLAnimationLabPredictionProbe`：`--prediction-probe --scene course`，校验 1.2 s 前向可视距离、墙面零穿透、贴墙滑动、0.45 m 台阶阻挡与迎面被挡后的 Idle 切换；
- `CBLAnimationLabMonkey`：`--monkey --seed 1 --no-diagonal`，4-cardinal 旧门禁（原生 8 由 native-8/continuous 覆盖）；
- `CBLAnimationLabMonkeyRootMotion`：`--monkey --seed 1 --rm`，RM 根位移消费；
- `CBLAnimationLabMonkeyCustomModel`：`--model <UAL1.glb> --monkey --seed 1 --no-diagonal`，验证 `--model` 仍加载默认 UAL2 supplement；
- `CBLAnimationLabSteady`：`--steady`，固定 W 10 s 后松开 3 s；
- `CBLAnimationLabSteadyRootMotion`：`--steady --rm`；
- `CBLAnimationLabStopProbe`：`--stop-probe`，满速行走后松键，检查播放率随速度下降、速度 <0.20 m/s 后切 Idle（9 tick）、Walk 最低 0.45×、关节步长 0.048 m；
- `CBLAnimationLabStartProbe`：`--start-probe`，Idle 按 W，检查 Walk 首次选中 tick、选中前位移、起步种植脚速度；融合档 `CBLDemoFusedStartProbe` 额外检查首次 Stance 前位移与主动加速度；
- `CBLAnimationLabTransitionProbe`：`--transition-probe`，交替 W/A/D，检查过渡期踝速度/关节步长相对稳态是否异常放大；
- `CBLAnimationLabSprintProbe`：`--sprint-probe`，校验正向 Walk ≈1.07 m/s（侧移 0.58 m/s）、Shift+W 后速度 >2.5 m/s 且进入 `Jog_*_Loop`、Shift+A 后保持 8 向连续 Run、`idle_run=0`（换向不闪 Idle）、左向速度与该向 Jog 片段 1.43 m/s 对齐、90° 切向沿原前进方向漂移 <0.70 m、转弯半径 <0.80 m、身体控制误差 <0.35 rad、过渡窗口骨盆横向膝 <0.14 m / 踝扭转 <1.2 rad、松 Shift 直接回 Walk、全停后进入 `Idle_Loop` 且速度 <0.2 m/s；融合档另检查前向 `SPRINT_PLAYBACK` 1.00±0.02，以及侧移主发力脚 `SPRINT_SIDE` 滑移均值 <0.40 / 峰值 <0.90 m/s；侧移目标速度由主脚支撑速度给出（左≈2.59 / 右≈2.97 m/s），1× 播放；`SPRINT_SLIP` 只打印诊断。有 Run/Jog 起止时校验 one-shot，没有时校验 Loop+斜坡；
- `CBLAnimationLabSprintProbeRootMotion`：`--sprint-probe --rm`，验证 RM 资产仍能奔跑；Jog 改输入积分后正向 ≈2.81 m/s、左向 ≈1.43 m/s、8 向连续层激活、Walk/Turn 的 RM 路径不回归；
- `CBLDemoFusedSprintProbe`：融合档 `--sprint-probe`，检查接触门控/表面速度下正向身体到 2.81 m/s、左向按 Jog 片段 1.43 m/s、左冲刺 90° 与收跑；前向/反向平地 Run 固定 1×（`SPRINT_PLAYBACK min=1.000 max=1.000`）；坡上 Run/Jog 巡航仍 1×、只有起步段重定时，摆动脚首次接地即锚定并算支撑相，侧移目标速度由主发力脚支撑速度给出（左≈2.59 / 右≈2.97 m/s），动画 1×；90° 切向保留 Jog 后前向冲量更久：`leftDrift` 4.61 m（门禁 1.10·v）、`SPRINT_SIDE dominant=0.39/2.04`（门禁 0.40·v 峰值），副腿不计滑移，`SPRINT_SLIP` 为诊断；“行走中按 Shift”现在播 authored Enter（跳过蓄力，探针 `enter=1`、`movingEntryOk` 要求 true）；
巡航播放率门禁 0.98–1.05（Enter→Loop 交接的过渡帧）。全停段前只再冲刺 90 tick：平地碰撞地面只有 ±40 m，180 tick 会把角色带出地面（y<0、接触预算为空、身体无摩擦匀速滑行），看起来像“停止段不减速”——这是场景边界，不是移动/动画缺陷；
- `CBLDemoFusedKeyboard8WayProbe`：融合档 `--keyboard-8way-probe`，检查左右换向时动画方向与速度方向夹角 < 0.22 rad；
- `CBLDemoFusedDirectionProbe`：融合档 `--direction-probe --scene flat`，八向逐向检查位移方向、支撑脚世界滑移、关节步长/加速度、切换/过渡、§13.6 比值与播放率对齐（“只有前进正常”的回归门禁）；
- `CBLDemoFusedQuickStopProbe`：融合档 `--quick-stop-probe --scene flat`，A 走稳 → D；急停时方向层在速度 <0.25 m/s 后才开始转，关闭急停的对照在 >0.25 m/s 时就转向；换向后 Walk 60/60、Idle 0、方向过渡固定 1×（不再把播放率压到 0）、关节步长约 0.075 m、种植脚世界速度均值/峰值 0.30/1.23 m/s；
- `CBLDemoDirectionPredictionProbe`：`--direction-prediction-probe --scene flat`，W 走稳后按 A 的预测方向跨距 <0.05 rad（速度已对齐时直线）；按住 W 以 2 rad/s 转视角时跨距 0.81 rad 且身体角速度 2.0 rad/s；10 rad/s 快甩的预测跨距 1.06 rad（限幅上限 3.2 rad，旧逻辑会继续旋转多圈）；
- `CBLDemoPredictionTrackProbe`：`--prediction-track-probe --scene flat`（转视角 15 tick 后停手），直线 walk/run 偏差 0.01/0.02 m、walk 转视角 0.01 m、walk 4 rad/s 快甩 0.01 m、run 转视角 0.03 m、4 rad/s 急甩 0.21 m；预测曲线收敛到视角瞄准后走直线，不会绕圈；
- `CBLDemoInputBufferProbe`：`--input-buffer-probe --scene flat`，WA→S 先松 A 的 W 过渡不得进入移动、最终 S 误差 <0.05 rad、方向层直切 >2.0 rad 且有过渡；全松 3 tick 不掉 Idle；A→D 直接对按单 tick 跳 3.14 rad、过渡 ~11 tick；
- `CBLDemoJitterProbe`：`--jitter-probe --scene flat`，周期 1/2/4/8 tick 的 A/D 来回净位移 0.000/0.000/0.001/0.028 m、主动冲量 0/0/2.9/35.5 N·s；连按保持 Walk 120/120、Idle 0，方向过渡固定 1×（旧版“制动段播放率降到 0”已不适用），动画行程按 authored 推进；ADAD/WSWS 姿态帧持续推进；`blocked_flat_cleared=1 wall_blocked=1 blocked_high idle=0 blocked_low idle=1`；W/S 交替在输入当 tick 按新方向发力，因此末速允许非零，门禁只守净位移/不跑飞/不切 Idle；
- `CBLDemoFusedEnterProbe`：`--enter-probe --scene flat`，W/WA/WD/A/D 的 Enter 蓄力期身体位移 0.000 m、片段从第 1 tick 推进、蓄力结束（片段 0.20 s）那一帧起步、Enter 末帧滞留 0 tick、Loop 交接无停帧；S 无 authored Enter，当帧进 Bwd 循环；
- `CBLDemoFusedKeyBrakeProbe`：`--key-brake-probe --scene flat`，走路 A→D / W→S 峰值减速度 1.23–1.42 g、奔跑 W→S 1.41 g 并在 47 tick 内停住（旧实现只刹到 2.8 m/s）；5.53 m/s 下奔跑转行走 42 tick（0.70 s / 3.18 m，脚滑 2.14 m/s，重定时前 3.77）、奔跑转停止 46 tick（0.77 s / 2.75 m，脚滑 1.91 m/s，重定时前 2.84）；制动段 Walk 按身体速度重定时（上限 2.45×，受 0.22 m 单帧关节步长门禁约束）；切向 W→A 峰值 1.47 g、保持段让步幅权威让位制动（脚滑 3.57 → 2.62 m/s）；所有场景单 tick 速度跳变 ≤16 m/s²（修竖直动量伪影前 185 m/s²）；Lean 权重均为 0（Turn-in-Place 只属于相机转向）；
- `CBLDemoFusedCameraTurnProbe`：`--camera-turn-probe --scene flat`，走路 4/10 rad/s、奔跑 1.5/4/10 rad/s 与 90° 鼠标急转：奔跑速度保持 5.40–5.51 m/s、播放率恒 1.00、转速 1.5–2.5 rad/s（Lean 快速转向）、Lean 0.90–1.00、身体-速度夹角 ≤0.05 rad、支撑脚横向速度 0.06–0.12 m/s、驱动脚滑移 P95 0.14–0.22 m/s；走路 1.78–1.80 rad/s（最小半径 0.60 m）、横向 ≤0.57、播放率 1.14–1.18；
- `CBLDemoFusedSideDriveProbe`：`--side-drive-probe --scene flat`，左右侧移奔跑的推进 tick 100% 落在主发力脚支撑相（反向侧移旧实现 89%）、双支撑载荷份额 ≥97%；
- `CBLDemoFusedRunSteerProbe`：`--run-steer-probe --scene flat`，W→WA/W→WD/WA→WD 的最低速 4.76–4.93 m/s、45° 转向 **14 tick（0.23 s，旧 1.8 s）**、90° 33 tick、无 Idle/Enter/Walk、切换 tick 均有过渡；**Lean 快速转向权重 0.59–0.86**、stride 与速度夹角 0.15–0.73 rad（旧 0.78–1.57）、播放率全程 1×；脚滑 p95 0.38–0.96 m/s（旧 3.66，步幅响应 0.05→0.012 s），残余是换脚瞬态的摩擦饱和；**WA→D（135°）现在保留 Jog**：walk tick=0、片段切换=0、最低 0.81 m/s（旧实现掉到 0.29 m/s 并临时播 Walk），切向只会因矢量重定向短暂掉速；`--stride-lock` 是非物理 A/B（0.85 s 转向、脚滑更低）；
- `CBLDemoFusedHardCutProbe`：`--hardcut-probe --scene flat`，六方向 Idle 起步与走/跑/停生命周期的片段切换全部有活动过渡，运行时与显示姿态躯干单帧步长 ≤0.069 m；
- `CBLDemoFusedBrakeFootProbe`：`--brake-foot-probe --scene flat`，奔跑停步/相机转向、走路停步、A→D 的显示姿态加速度不超过运行时动画的 1.2×+40 且 <700 m/s²、单帧姿态步长按播放率折算（基准 0.22 m；4× Walk 制动步态实测 0.316 m 仍通过）；
- `CBLDemoFusedStartProbe`：融合档 `--start-probe`，Walk 第 0 tick 选中、preWalk 0.001 m、preStance 0.000 m、forcePreStance 0.00、种植脚 0.88 m/s、关节步长 0.070 m；
- `CBLDemoFusedOppositeProbe`：融合档 `--opposite-probe`，Walk/连续层 1.000/0.933–1.000、片段切换 0–1、最大关节步长 0.076–0.108 m；
- `CBLDemoFusedStopProbe`：融合档 `--stop-probe`，松键后 Idle 第 7 tick、Walk 最低 0.73×、关节步长 0.048 m；
- `CBLAnimationLabTurnProbe` / `CBLAnimationLabMovingTurnProbe` / `CBLAnimationLabReverseProbe` / `CBLAnimationLabSpin`：站立分层、移动转向、反向视角与腿部几何诊断；Spin 使用 `--spin --no-diagonal` 的 4-cardinal 基线；
- `CBLAnimationLabCameraSpinProbe`：`--camera-spin-probe`，W/W+Shift + 连续 10 rad/s 转视角 0.5 s，检查 Walk/Run 的连续跟转（起步 ≤ 2 tick、角速度 > 3 rad/s、无反向步态；Run 还要求 body/velocity < 0.60 rad）与 `--camera-freeze` 冻结（走向不漂移）两种模式；
- `CBLAnimationLabCameraFollowProbe`：`--camera-follow-probe`，模拟 0.18 m 台阶上下与 1.2 m 高台落差，断言相机注视点单 tick 位移 ≤0.07 m、0.5 s 残余误差达标、无过冲；
- `CBLAnimationLabForeAftProbe`：`--fore-aft-probe`，W→S / W→A，检查直接切 Bwd/L、身体不转、路径不扫圆；W→S 还校验 MM 过渡 `PlaybackScale=1.000` 与接触脚反向发力，防止旧 `authoredScale` 把 W→S 抬到 1.84×；
- `CBLAnimationLabContinuousProbe`：`--continuous-probe`，模拟左摇杆 24 个角度，检查 8 段 Walk 混合覆盖、方向跟随与关节步长；融合档同路径由 `CBLDemoFusedContinuousProbe` 覆盖；
- `CBLAnimationLabOppositeProbe`：`--opposite-probe`，D 按住时按 A 必须变 WA；W/S、A/D 快速来回保持 Walk、无 clip 切换；
- `CBLAnimationLabKeyboard8WayProbe`：`--keyboard-8way-probe`，W→WA→W→WD，要求连续层全程激活、无过渡重开、平滑方向与速度方向最大夹角 < 0.22 rad、关节步长 < 0.12 m；
- `CBLAnimationLabNative8Probe`：`--native-8-probe`，关闭连续层，检查 8 个方向是否分别选中 8 个原生 Walk；
- `CBLAnimationLabRecordReplay`：`--record-selftest`，脚本输入落盘后重新解析并逐 tick 重放；

门禁：

- `maxJointStep < 0.12 m`；
- 种植脚必须至少有一个稳定 Support 样本，平均世界速度 < 0.6 m/s（steady）/ < 1.0 m/s（monkey）；
- 夹紧 < 400 tick；
- 移动中输入时不得选 Turn 片段（`turnMoving=0`）；移动转向探针要求甩视角后**起步 ≤ 2 tick**（无“先顿一下”；冻结检查模式豁免）、maxYawRate 不超过快速档、153° 响应 ≤ 54 tick（0.9 s）、身体/速度夹角 < 0.60 rad、上身先导 > 0.10 rad、步频加成 > 1.05；连续层未激活时才禁止非 Forward Walk 主片段；
- 反向视角探针：相机甩到角色正面时，W/A/D/W+A/W+D 的每一帧都不得选中 `Walk_Bwd*`；只有 S 允许（且必须）选中 `Walk_Bwd_Loop`；W/A/D 瞬转场景必须分别出现 `Walk_Fwd/L/R_Loop`；每个场景至少一半 tick 必须是 Walk（防止卡在 Idle 滑行）；
- 相机甩动探针：10 rad/s（超过角色可转的 6 rad/s）转 0.5 s。默认连续模式要求起步 ≤ 2 tick、平均转向角速度 > 3 rad/s、停手后 1.5 s 内与最终视角差 < 0.35 rad、连续层激活且无 `Bwd`；`--camera-freeze` 检查模式要求 body 漂移 < 0.30 rad、前进 > 0.40 m，停手后同样收敛；
- 相机竖直跟随探针：台阶上下单 tick 位移 0.0196 m、0.5 s 残余 0.0056 m、无过冲；1.2 m 落差单 tick 0.0667 m、0.5 s 残余 0.053 m、无过冲；
- 连续方向探针：24 个角度（15° 步进）+ WD→WA 90° + W→S 135°，最大方向误差 < 0.17 rad、Walk 帧占比 > 95%、连续混合激活占比 > 90%、关节步长 < 0.12 m；当前实测误差 0.047、占比 1.000、步长 0.117 m；
- 原生 8 向探针：8 个 45° 方向的实际片段必须逐一等于 `Walk_Fwd/Fwd_L/L/Bwd_L/Bwd/Bwd_R/R/Fwd_R_Loop`，当前 8/8；
- 键盘对按探针：D 按住时按 A 的局部方向必须直接到 +45°（误差 < 0.20 rad）；W/S、A/D 快速来回时 Walk 占比 > 95%、连续混合占比 > 90%、clip 切换 ≤ 1、关节步长 < 0.12 m；当前 45.0°、1.000/1.000、0 次、0.106 m；
- 键盘 8 向换键探针：W→WA→W→WD 窗口内 Walk/连续层占比均 > 99%、过渡重开 0 次、主片段切换 0 次，平滑方向与速度方向最大夹角 < 0.22 rad，WA/WD 局部方向误差 < 0.17 rad，关节步长 < 0.12 m；当前融合档夹角 0.154 rad、步长 0.090 m、方向 45.0°/-45.0°。纯动画子集是裸输入诊断路径（不去抖），5.5 rad/s 时连续层姿态门禁会超，因此保持 4.5；
- 地形（墙）：正面停在“墙面 − 0.30 m”（±0.06 m）、横向漂移 < 0.05 m、脚底无抬升，且动画必须回到 Idle；贴墙 W+D 的 X 停住、Z 滑行 > 2.5 m、速度 > 0.6 m/s；
- 地形（台阶）：0.15 / 0.25 m 两级踩得上去（峰值 0.25 ± 0.02 m），0.45 m 一级停在“前脸 − 0.30 m”（±0.08 m）并回到地面；接地：支撑相残差超过 4 cm 的帧 ≤15%、最大悬空 ≤0.15 m、最大穿透 ≤0.15 m；可见高度连续（重基帧单 tick ≤0.06 m）；当前 bad=0.01、悬空 41 mm、穿透 140 mm；
- 地形（楼梯）：峰值 1.08 ± 0.03 m、下行回到地面且走过整段楼梯（坡尾 + 0.3 m）、逐脚支撑高差 > 0.08 m、单 tick 抬升 ≤ 0.20 m（不瞬移）；接地与台阶同一组门禁，另加单脚抬脚 ≤0.25 m、支撑脚抬升 ≤0.25 m、显示姿态最弯腿伸直比 ≥0.60（不折膝）；当前 bad=0.03、悬空 87 mm、穿透 108 mm、重基帧可见位移 4 mm、legRatio 0.67；
- 地形（楼梯 Idle）：两脚跨在 1.08 m 平台与 0.90 m 台阶上，分别验证“中心在高踏面”“中心在低踏面”、平地脚底和楼梯脚底；显示根 `|RootOffset| < 0.20 m`（接触脚最低差值，不用中心）、两脚 `SoleWorld.Y - SurfaceHeight > -0.02 m`、支撑高差 > 0.10 m；当前 root=−0.174、clearance=0.006；
- 地形（楼梯 Turn）：站在平台/台阶边缘原地转 90°，要求选中 Turn90 片段且逐 tick 两脚 `SoleWorld.Y - SurfaceHeight > -0.005 m`；摆动脚不下拉；当前 clip=Turn90_R、clearance=−0.003；
- 地形（坡侧面）：从 z 侧正面走向 22° 坡体高侧缘，中心必须停在侧墙外 `radius - 2 cm`，不得穿进渲染的绿色侧壁；从 -Z 低侧缘走向 12° 坡（局部侧墙 0.106 m ≤ 台阶高）必须踩上，`endZ` 越过侧缘、`endY` = 局部坡高（±0.03 m）且保持 Walk；
- 地形（阻挡动画）：用只含竖直三角形、没有盒体障碍的墙验证预测看不到的阻挡路径；角色停在“墙面 − 半径”，`Blocked=1` 且片段为 `Idle_Loop`，不允许原地播 Walk；
- 地形（坡）：12°/22°/32° 的峰值等于 3·tanθ（±0.08 m）、支撑法线 y 等于 cosθ（±0.06）、下坡回到地面且越过坡尾；同时门禁脚部接地（支撑相残差 >4 cm 的帧 ≤15%、单帧 ≤0.15 m）与脚掌朝向（权重 1.00）；50° 对照坡停在坡脚（≤ 坡起点 + 0.12 m）且不抬升（< 0.10 m）；
- 地形（坡面 Idle）：站在 32° 坡上不动 150 tick，两脚 `PitchWeight ≥ 0.90`、`|Clearance| ≤ 0.03 m`（脚掌要完全贴到坡面上，不能趾尖点着坡、脚跟悬空）；当前 pitch=1.00、clearance=0.000；
- 平地走停（`flatIdleSettle`）：平地上走 150 tick 再停 120 tick，移动中支撑脚 `Lift ≤ 0.04 m`，停下后两脚 `|Clearance| ≤ 0.02 m`、`|Lift| ≤ 0.02 m`、`SoleWorld.Y − SurfaceHeight ≤ 0.025 m`、根偏移在 `[-0.30, 0]` 内（回归“平地停下来浮空/陷进地面”与冻结平面锚错）；当前 walkLift=0.010、clearance=0.006、settleLift=0.000、soleRise=0.000、root=0.000；
- 猴子测试（`--monkey`）：30 个种子 × 7k tick，支撑相 `|Clearance| >3 cm` 的帧 ≤10%、单帧悬空 ≤6 cm、单帧穿透 ≤10 cm；当前 30/30 通过，最坏悬空 49 mm、穿透 53 mm（单帧瞬态）；
- 地形（高台/窄梁）：高台峰值 1.20 ± 0.03 m 后走出台沿回到地面；窄梁 0.25 m 高、至少 2 s 保持在梁上；
- 预测（`--prediction-probe`）：开阔地末段采样 1.20 s、1.2 s 可见距离 > 1.25 m 且无接触；正对墙时预测末段不越过“墙面 − 半径”（overshoot < 0.03 m）、被挡后 predicted < 0.10 m 且进入 Idle（idleFlag / idleClip > 0）、角色停在面 − 半径 ±0.08 m；W+D 贴墙时仍有切向速度 > 0.40 m/s、保持 Walk、横向位移 > 0.80 m 且不触发 Idle；0.15/0.25 m 低台阶不产生接触，0.45 m 台阶按墙截断；50° 斜坡接触且 headOn、中心停在坡脚前 ≥ 0.15 m（前缘按半径截断）并进入 Idle；12° 斜坡无接触、中心越过坡脚 > 1 m 且预测采样高度 > 0.40 m（贴坡而非穿坡）；从坡体侧面接近时 contact > 20、headOn、中心停在侧缘前 0.15–0.50 m 且进入 Idle；W→A 直接换向后，融合档预测曲率峰值在 0.10–0.80 rad（有界短弧），动画子集的 Velocity 当帧对齐、只要求直行基线 < 0.05 rad；转视角与快甩的圆弧限幅由 `--direction-prediction-probe` 覆盖；
- 录制/回放：`REPLAY_OK`（片段逐 tick 一致、末位置误差 < 1 mm）；日志必须能重现录制时的片段序列（自检包含一段 Shift+W 奔跑），否则说明录制漏了状态；
- 停步：松键后 `idleTick ≤ 12`（0.2 s 内切 Idle）、Walk 最低播放率 `≥ 0.55`、停步段不得出现 `Walk_Bwd`；
- 起步：松手按 W 后 `walkTick ≤ 2`、Walk 选中前身体位移 < 0.05 m、起步种植脚速度 < 1.2 m/s、关节步长 < 0.10 m；第一只 Support 脚即按完整接触力发力（`forceAtStance > 0.20`），不再要求第一帧 0 力；
- 过渡：过渡期踝速度 ≤ 稳态 **1.20×**、过渡关节步长 < 0.06 m；当前 350 ms inertialization + 直接 cardinal 切换实测 1.12× / 0.041 m，300 ms 时 1.25×，200 ms 时 1.86×、旧 crossfade 2.01×；
- 奔跑：Walk 段速度 1.0–1.45 m/s 且片段含 Walk；Shift+W 后速度 >2.5 m/s 且片段含 `Run_` 或 `Jog_Fwd_Loop`；Shift+A 后同样保持奔跑且速度与该向 Jog 片段（1.43 m/s）对齐、90° 切向前向漂移 0.47 m（<0.70 m）、转弯半径 0.37 m（<0.80 m）且身体/控制帧误差 <0.35 rad；Walk→Run 窗口骨盆横向膝 <0.14 m、踝扭转 <1.2 rad；没有 Run/Jog 起止时不得观察到 one-shot，有则必须观察到；松 Shift 后 ≤30 tick 回 Walk；全停后进入 `Idle_Loop`（不能是 `Crouch_Idle_Loop`）；最大身体/速度夹角 <0.35 rad、无 `Walk_Bwd`、奔跑段位移 >1 m；当前 UAL 默认 Jog 正向 2.81 m/s、左向 1.43 m/s（逐片段实测）、正向 Walk 1.07 m/s、侧移 Walk 0.58 m/s、Run 转弯半径 0.35 m，膝横向 <0.14 m；
- 前后/左右：W→S 段 body 漂移 < 0.20 rad、横向漂移 < 0.30 m、沿原方向后退 > 0.50 m、末速度向后、clip 含 `Bwd`，MM 过渡播放率 1.000、接触脚反向发力=1；W→A 段 body 漂移 < 0.20 rad、左移 > 0.40 m、末速度向左、clip 为 `Walk_L`；
- `--pivot-lock` 是实验项，默认关闭；固定单脚在大角度仍可能把膝/踝拉向外，因此不进入 CTest 门禁；
- `--turn-probe` 增加最终显示姿态膝横向门禁：Turn90 路径 < 0.14 m，走 Turn180 的请求（>133°）< 0.18 m；`displayKnee` 同时打印。
- MM 模式下 `MotionMatchingReady` 为真、确实搜索过帧，并统计 `mmClips` / `mmTrans`（片段切换数与过渡生效 tick 数）。

猴子测试要求实际观察到 Idle_Loop、4 个 cardinal Walk（Fwd / L / Bwd / R）、Turn90_L/R、Turn180_L/R 和位移；对角变体默认排除（身体朝向约定不同，见下）。

跑多个 seed：

~~~cmd
pwsh -File Test/Animation/Monkey/monkey-anim-lab.ps1 -Seeds 10
~~~

Full regression:

~~~cmd
ctest --test-dir Build/out/dev --output-on-failure
~~~

## 已知边界

- Motion Matching 是经典数据库版，没有 LMM / 神经搜索；
- 交互式启动的默认场景是测试地形（`--scene flat` 回平地，`--scene full` 是集成场景）；三者都不做场景脚本或 Kernel 接触求解（**动画子集**；融合档由内核接管位移与接触）；
- `--scene course` 在动画子集里是**移动壳**的地形测试场：渲染 + 盒体/三角面碰撞，不接 Kernel 接触求解，也没有跳跃、重力、贴坡姿态；坡度门限只作用于“往上坡走”，不会把角色从陡坡上滑下去。融合档的同一场景由内核参考世界接管，接地、摩擦与滑移门禁见上文；
- 地形上的动画仍是平地 Walk 片段：UAL 没有台阶/坡面专用片段。显示层接地只修支撑面、显示根与逐脚 IK，没有 authored 楼梯步态、支撑脚水平锁或踏面落脚规划；台阶上仍可能滑步、落在踏步边缘，摆动脚也可能从立面里穿过一两帧，不能当作“真正的楼梯动画”；
- 显示根重基只在显示姿态里生效，不回写 `Movement.Position`：胶囊高度仍由移动壳决定，物理/相机跟随与可见姿态最多差 0.30 m（相机竖直跟随另做平滑）；
- 坡面脚掌只做整体俯仰（同一坡面按法线、坡脚按趾跟连线），没有逐趾/逐跟的扭转让位：32° 坡上后脚（身体侧后方 0.3 m、地面低 0.19 m）受腿长限制会有几厘米离地，属于收步；陡坡上要完全贴地需要缩短步幅或独立 foot placement；
- 脚**越过边缘**（坡侧面、台沿、台阶立面外侧）时脚底下方 0.6 m 内没有支撑面，该脚保持 authored 姿态悬在边缘外：这是“站在悬崖边把脚伸出去”的物理结果，不是接地失败。要让它踩到更低的面上需要水平 foot placement / 落脚规划；
- 刚体脚站在**凸屋脊**上时只能踩在脊线上，趾/跟两端会各飘几厘米（坡面 32° 时约 1–2 cm，屋脊越尖越明显）；这是刚体脚 + 尖脊的几何结果，脚掌逐趾扭转才能完全贴合；
- 脚锁、姿势空间地面重基、根账本、长时程搜索仍默认关闭；代码与单测存在，但 Lab 还没有把它们接成验收路径；
- 奔跑使用 UAL 的 8 个 Jog 循环，手动绑定并做连续 8 向混合；起跑片段来自生成的 `UAL_JogEntry.glb`（`Jog_Enter` + 45° 对角两条），后退起跑没有 authored Enter。Sprint 已从 Lab 的数据库和播放路径删除。Shift + WASD 任意方向时身体跟控制帧，速度方向相对身体取 8 向权重；相机转向的控制帧/身体/方向层共用 `min(TurnDirectionTractionMps2/v, v/0.60)`（5.5 m/s 下 0.64 rad/s、走速下 1.78 rad/s），并按视角需求先刹车：`v ≤ a_turn/ω`，急转把步态切成 Walk 制动步态、转完回 Jog。`--rm` 下 Run/Jog 改走输入积分并把 Jog 帧速度改写为 2.8/0，Walk/Turn 继续消费 RootDelta。
- 移动转向是“按接触预算限速的控制帧 + 8 向连续层 + Turn-in-Place 的 Lean 混合 + 支撑脚 pivot + 上身先导”：没有 authored 的 moving-turn 片段，Lean 只是 `Jog_Fwd_LeanL/R` 的同相位混合；支撑脚由显示层 pivot 锁按世界锚点按住（落地当 tick、权重 0.90、断裂 0.22 m），但它只吸收残差，不能改变接触预算。要更贴近 AAA，需要 authored 的移动转身/急转片段；速度方向在奔跑转向里平均只能转 `a_turn/v` 的一半左右（接触只在支撑相出现），所以转弯半径明显大于 Walk；
- 站立 Turn 的 pivot 锁只作用于最终渲染姿态，不写 MotionReport/搜索状态；支撑脚在 Turn 开始时选定，中途换脚不会重新选；默认关闭；
- `--rm` 只消费水平 root 位移；root yaw 已由 RM Turn 链路处理，非 Turn RM 片段的 root yaw 仍不消费；
- UAL1/UAL2 没有 Walk_Start / Walk_Stop，也没有 Jog/Run 收跑；Walk 起步靠 MM + 惯性化，Run 起跑用生成的 `Jog_Enter`（有 authored Enter 时按片段进度切 Loop），收跑靠循环 + 减速。自定义资产若提供 Run_Start/Run_Stop，会按 one-shot 播放；
- 移动没有跳跃、重力或完整角色胶囊；坡度只做“不可行走上坡阻挡”，没有贴坡姿态、摩擦滑落与下坡限速；
- 前向预测只做**碰撞截断/贴墙/陡坡阻挡**，不做绕行避障或导航：移动壳不会绕路，预测也不该提前弯向空隙；预测是目标驱动曲线 + 地形探针，不是完整胶囊物理模拟；只处理“向下可命中的地面/坡面 + 盒体”，任意竖直三角形墙不在预测障碍列表里（移动壳的 `Blocked` 兜底，预测线在这类墙上可能短暂显示畅通）；悬挑/天花板依赖盒体代理；场景盒体超过 64 个时预测只看最近一批；
- 调试面板与叠加层是宿主侧绘制，不属于仿真；探针/headless 不初始化 ImGui。默认叠加层只有 MM 查询/候选与关节十字，见 [DebugUi.md](../Implementation/DebugUi.md)；
- 动画质量仍需人眼判断；数值门禁只能抓跳变/脚滑，不替代观感。

## 2026-10 连续性修复

- 非循环片段末帧不再被 `SetTime` 的 fmod 折回第 0 帧：`AnimationPlayer::SetClip(..., false)` 在 duration 处 clamp；Turn/one-shot 的末帧跳变已消失。
- 原地片段的脚特征不再减合成 RootPosition，Walk 循环内不再出现 1.4 m 漂移。
- 轨迹方向特征改为角色朝向，侧移/后退片段能正常被选中；默认 4 cardinal Walk 稳定 4/4。
- 对角 Walk 的 body yaw 平均 20°–45°，与相机朝向的 strafe 约定不一致，会形成罗圈腿/膝内扣；2026-10 时默认排除。2026-11 起默认开启原生 8 向搜索（`--no-diagonal` 回退 4 cardinal），用连续层补 45° 之间的角度；body yaw 的偏转是原生对角片段的直接取舍。
- 查询姿态改为原始目标姿态（QueryPose/QueryHistory），脚锁不再通过查询反馈造成“锁脚→换帧”。
- 根账本 Blended 从累加改为低通；不再每帧 clamp 并清空脚锁。
- Inertialization 角速度按 |ω|·dt 积分，去掉固定时长硬 Reset；转身残余不再在 0.48 s 被一刀切。
- 脚锁锚点改为世界空间、只锁水平；IK 极点用当前膝盖方向；夹紧不再回写锚点。
- 搜索从 30 Hz/0.78 改为 10 Hz/0.82/12 tick（覆盖 200 ms crossfade），减少过渡未收敛就重叠。

## 2026-10 本轮修复

- 头部关节查找改为 `Head` / `head` / `head_01` 顺序，修正 UAL 的 `Head` 大小写；上半身 twist 权重按有效关节归一化，不再把 head 的权重叠到 neck。
- 非 RM / 缺失 Turn 片段时允许控制器按片段速率补角；等待窗口结束后回退到 8 rad/s 追视角，不再卡在旧朝向。
- `--rm` 在运行时逐帧剥离 Extract 片段的水平 root 位移，Lab 消费 `RootDelta` 驱动位置；Walking 循环不再回跳。
- 脚滑门禁改为按数据库 Support 相采样、跳过 crossfade/换片段/转向/teleport，要求样本 > 0，并用平均世界速度而非单帧最大值；landing/toe-off 的单帧噪声不再误报。
- `--model` 默认仍加载 UAL2 supplement，新增 `--supplement` / `--no-supplement`；只有补充资产缺失时才回退到 `Walk_Loop`。
- `--headless` 改为驱动真实 `TickLab()`，断言 MM ready/搜索/位移；新增 state machine、RM、custom model、full scene 的 CTest。
- 支撑面改为逐脚向下 trace，使用实际命中点/法线/材质摩擦；新增 `--scene full`。
- 移动转向：朝向和速度方向都按 2.5 rad/s 限速；相机 180° 反转时速度不会瞬间反向，避免选中 Walk_Bwd；新增 `--turn-move-probe` 身体/速度夹角门禁。
- 上一条只限速了实际运动，查询轨迹仍用相机相对的 `DesiredVelocity`（输入意图）直接外推：移动中把视角甩到角色正面时，意图瞬间反向而身体/速度还在原方向，轨迹整条朝后，搜索会切到 `Walk_Bwd` 并随 10 Hz 搜索反复换片段，表现为向后摔倒般的倾斜抖动。查询改为从当前速度出发、按同一组转向/加减速限速预测 0.2/0.4/0.6 s 的可达轨迹（静止起步按 wish 加速、松输入沿速度滑行减速）；新增 `--reverse-probe` 覆盖 W/A/D/W+A/W+D 的瞬转、连续甩相机与绕转，门禁除 S 外不得选 `Walk_Bwd`。
- 相机可以比角色转得快一个数量级（录制实测 1000°/s 以上），仅限速查询还不够：视角仍会瞬间领先身体 180°，键位点按会拉开速度/身体夹角，片段照样在 `Walk_Fwd/L/Bwd` 之间跳。新增 `LabMoveState::ControlYaw` 控制帧（移动 2.5 / 站立 8 rad/s 跟随视角），WASD、身体朝向、查询方向特征统一用控制帧；原始相机只负责观察，可自由绕到正面。同一份 47 s 录制（W 按住 + 快速甩相机 + W/D 点按）从 295 帧 `Walk_Bwd`、`maxWishBody=177.5°`、11 次换片段降为 **0 帧 `Walk_Bwd`、`maxWishBody=90°`**，只剩 `Walk_Fwd` 与松开按键时的 1 帧 `Turn90`。
- 控制帧把对角输入稳定在 45°，反而暴露了 4 cardinal 数据库的 Idle 陷阱：Idle 零位移特征比最近的 Walk 便宜，`W+D` 会卡在 Idle 滑行。移动查询新增 `MotionQueryFlagLocomotion`（候选限定 Walk；当前不是 Walk 强制切换，已是 Walk 走改进阈值），方向门限 45°→30°；`--reverse-probe` 新增 W+A/W+D 的 20 rad/s 甩动场景与“至少一半 tick 在走”门禁，全部通过。
- 停步慢放：松键后没有输入，但 locomotion flag 仍把速度 ≥0.2 m/s 的片段限定为 Walk；旧逻辑在 0.75 m/s 就切 Idle，身体还在滑、动画已经站立。现在播放率 = bodySpeed / authored 随速度线性下降，速度 <0.20 m/s 才撤销 locomotion、取消过渡并请求 Idle-only 搜索：实测 Idle 9 tick 接上、Walk 最低 0.45×；新增 `--stop-probe` 门禁（idleTick ≤ 12、关节步长 <0.12 m、停步段无 Walk_Bwd）。
- 站立 Turn：峰值角只用于 Turn90/180 分类，片段整段播完；新请求立即 `CancelTransition()` + 搜索（Idle 的 350 ms 帧切换过渡会把 0.25 s 请求窗口挡住）；上半身退出速率 4 rad/s，避免进入 Turn 时头胸快速回正。
- 过渡观感：旧 crossfade 同时推进 source/target，target 速度被权重从 0 拉到 1；200 ms 时方向切换的偏移还要在 0.2 s 内把脚从旧相位拉到新相位，实测过渡踝速度是稳态 1.86–2.01×，就是“衔接处忽然变快”。Lab 默认改为 **inertialization**：target 全速播放，切换瞬间的显示姿态差作为偏移按 smoothstep 衰减，且用上一 tick 的 `FinalPose` 做 old pose，连续切换不跳变。350 ms 后 W/A/D 方向切换的踝速度 1.12×、过渡步长 0.041 m；Turn 片段保持 200 ms，避免慢速 120° 转身在片段结束前没送到目标角。新增 `--transition-probe` 门禁（过渡踝速度 ≤ 稳态 1.20×、步长 < 0.06 m）与 `--crossfade` A/B 开关。
- 步行前后/左右：旧 `StepMovement` 把速度方向按 2.5 rad/s 旋转，满速 W→S 会沿半径 0.48 m 扫半圆、W→A 扫四分之一圆，看起来就是“前后左右都要转圈”。现在速度直接向 wish 向量加减速：W→S 先走零请求急停保持段（查询速度仍跟新 wish），保持段结束后接触脚先刹旧动量再推新方向；W→A/D 直接侧移；身体仍朝控制帧，不跟着速度方向转身，动画按相对方向进入 8 段 Walk 混合，过渡固定 1×；纯 S 的候选锁到 Backward 并排除斜向，避免 Bwd_L→Bwd 二次过渡。`--fore-aft-probe` 实测 W→S：body 漂移 0.000 rad、横向 0.00 m、后退 1.79 m、`Walk_Bwd_Loop`，过渡播放率 1.000、反向发力=1；W→A：body 漂移 0.000 rad、左移 1.64 m、`Walk_L_Loop`。
- 原生 8 向 + 连续无极 Walk：之前搜索只启用 4 个 cardinal，斜向输入只能落到最近的 cardinal，45° 之外没有真正的方向动画；现在默认启用 UAL2 的 8 个原生方向 Walk（`--native-8-probe` 实测 8/8 方向分别命中 `Walk_Fwd/Fwd_L/L/Bwd_L/Bwd/Bwd_R/R/Fwd_R`）。运行时增加 `LocomotionBlendConfig`，在这 8 个原生循环上按局部速度方向取相邻两段插值；当前 Walk 片段只提供归一化相位，8 段共用相位；方向段用 smoothstep，小角度以 3 rad/s 跟随，>15° 部分按 2.5 gain 加速、封顶 6.5 rad/s，WD→WA 直接连续扫过 `Fwd_R→Fwd→Fwd_L`，不再做整体 pose crossfade。键盘 A/D、W/S 对按时以最后按下的一侧为准（D 按住时按 A 立即变 WA），并在速度过零时保留上一混合方向，不再退化成 Idle/搜索；`--opposite-probe` 实测 pairDir 45.0°、Walk/混合 1.000、clip 切换 0、关节步长 0.107 m。连续 Walk 时跳过 Walk→Walk 搜索，停步/转向仍照常；`--no-continuous` 可回到纯原生 8 向硬切，`--no-diagonal` 回退 4 cardinal。左摇杆直接映射连续方向/模拟速度；键盘仍覆盖 8 个 45° 方向，任意角度由混合层补齐。`--continuous-probe`（15° 步进 24 个角度 + WD→WA 90° + W→S 135°）实测方向误差 0.000、Walk/混合占比 1.000/1.000、关节步长 0.117 m；`--replay` 的录制头新增 `continuous=0/1`。
- 起步平移：Idle 阶段 10 Hz 搜索可能正处在一次 Idle→Idle 帧切换过渡里（BlendActive=true），按 W 后搜索被挡约 0.1–0.3 s，身体先加速、动画还停在 Idle，实测走 0.13 m 才切 Walk。现在按 W 的沿上 `CancelTransition()` + 立即搜索，起步 Idle→Walk 过渡改为 180 ms；实测 Walk 在 tick 0 选中、选中前位移 0.001–0.002 m（原 0.13 m），起步种植脚速度约 0.88 m/s（融合档）/ 0.92 m/s（动画子集）。新增 `--start-probe` 与融合档 `CBLDemoFusedStartProbe` 门禁（walkTick ≤ 2、preWalk < 0.05 m、种植脚 < 1.2 m/s、关节步长 < 0.10 m）。
- 相机甩动“卡住”：控制帧只按 2.5 rad/s 追视角，按住 W 持续快转相机时角色会一直走半径 ≈0.48 m 的小圆，镜头绕到正面看就像卡住/倒着走。现在视角单 tick 变化超过 `ControlFreezeRateRadPerSec`（默认为快速转身速率的 1.2 倍）时冻结控制帧 0.15 s，角色保持当前走向、相机只负责观察；停手 0.15 s 后控制帧再按移动转向速率追上视角。`--camera-freeze` 打开该检查模式；`--camera-spin-probe`（6 rad/s 转 0.5 s）实测 body 漂移 0.000 rad、停手 1.5 s 后与最终视角差 0.000 rad、前进 1.16 m、始终 `Walk_Fwd_Loop`。
- 日志自动化：可视化启动即逐 tick 写 CSV（每 60 tick flush），同目录 `.summary.txt` 每 2 s 自动刷新、退出写 final；启动/退出打印绝对路径，F9 只是可选 flush+复制。`--hidden` 的截图/自动测试不落文件。
- pivot 软支撑锁保留为 `--pivot-lock` 实验项；当前原型换脚/重锚仍有脚速和关节步长尖峰，不能作为默认。默认关闭，腿部完全走 authored Turn/Idle。
- 转身片段按“终点角最接近请求”选：45°–133° Turn90、>133° Turn180，片段整段播完（截断会在抬脚相掐断片段、末帧关节跳变 0.24 m）；剩余角由头/腰 twist 承担并限幅 45°。Turn 结束请求 `MotionQueryFlagIdle`，收尾搜索只允许 Idle，避免选到 Walk_Bwd。显示姿态膝横向门禁：Turn90 < 0.14 m、Turn180 < 0.18 m。
- FootPhase 标注增加 2 帧迟滞；crossfade 期间脚锁/重基改用 source/target 混合后的有效脚相位，并在任一侧为 Turn 片段时跳过脚锁。
- 启动时窗口切相对鼠标模式可能补发 warp motion，造成相机/角色瞬间 Turn90；进入相对模式/重新获得焦点后 150 ms 内忽略鼠标 motion。
- （历史）180° 转身曾在 `turnProgress` 约 20° 时被误取消、控制器无动画补转；C 方案不再按剩余角截断/取消片段，这条归一逻辑随 `opposite/passed` 判定一起移除。

## 2026-11 移动快速转向

**症状**：按住 W 甩视角 180°，身体按 2.5 rad/s 转要 1.26 s，像“转不动”。分档提速后仍有一个
0.15 s 的死时间——大幅度转向会先顿一下再转。控制帧冻结阈值还写死 3 rad/s，而鼠标转 180° 的常用
速度就在 3 rad/s 附近，正常转视角会持续触发冻结，角色看起来不跟着转。

**根因**：单一 2.5 rad/s 同时服务小角度修正与大角度转身，两者需求相反；冻结是“检查模式”的辅助，
不该让默认路径在相机刚动时按住控制帧 0.15 s；冻结阈值也没有跟着角色能力走。

**方案**（四层，全部在 Lab 的移动壳与查询侧，不改运行时搜索）：

| 层 | 做法 |
|---|---|
| 速率分档 | 朝向误差 ≤20° 用 2.5 rad/s，≥60° 用 6.0 rad/s，中间 smoothstep；控制帧与身体用同一分档，档位取“视角到身体”的剩余角，避免控制帧→身体两段串联的滞后 |
| 冻结默认关闭 | 转向连续：甩视角当帧起步（实测 startTicks=0），不再有 0.15 s 的死时间；`--camera-freeze` 才打开检查模式，阈值 = 快速档 × 1.2（默认 7.2 rad/s） |
| 步频加成 | `MotionQuery.TimeScale = 1 + 0.25·(|yawRate| / 6)`（移动中、非 RM）：转身时支撑相更短，脚被身体拖着扫过的距离更小 |
| 上身先导 | 移动转身时 spine/neck/head 提前朝视角方向偏最多 15°，身体跟上后自然收回；直行误差≈0 时带 0.05 rad 死区不晃；站立大角度转身等待 Turn 片段搜索的 4–5 tick 内同样先导（`--turn-probe` 的 `startTick`=5 / `upperStart`=0） |

**实测**（`--turn-move-probe`，180° 甩视角；start = 身体开始转的 tick，response = 转到 153° 的 tick 数）：

| 配置 | start | response | bodyVelAngle | jointStep | 结果 |
|---|---|---|---|---|---|
| 2.5 / 2.5（旧速率） | 0 | 64（1.07 s） | 0.00 | 0.089 | 不满足响应门禁 |
| 2.5 / 4.5 | 0 | 37（0.62 s） | 0.00 | 0.089 | PASS |
| 2.5 / 6.0（默认） | 0 | 28（0.47 s） | 0.34 | 0.087 | PASS |
| 3.5 / 7.0 | 0 | 24（0.40 s） | 0.59 | 0.085 | PASS（临界） |
| 3.5 / 8.0 | 0 | 21（0.35 s） | 0.79 | 0.084 | 身体/速度夹角超 0.60，FAIL |

所有配置都是 `start=0`：甩视角当帧起步，没有死时间。8 rad/s 以上时速度的加速度跟不上身体角速度，
动画会退化成侧向步态（bodyVelAngle 0.79），所以默认停在 6.0。
`--move-turn-rate` / `--fast-turn-rate` 可现场 A/B；`--auto-move-turn`（按住 W + 4 rad/s 转相机）用于人工检查。

**边界**：快速转过身仍不是 authored moving-turn 片段——没有 walk-turn 资产、没有支撑脚锚定，支撑脚会随身体绕世界扫过；
`--pivot-lock` 仍是站立转身的实验项。要再上一个台阶，需要 walk-turn 片段或转身期间的支撑脚约束。

## 2026-11 键盘八向换键

- 键盘换向的卡顿来自两层叠加：两段插值（线性或 smoothstep）在 45° 锚点只有位置连续——线性折角，smoothstep 端点斜率为 0 会停顿；Lab 又沿用运行时默认的 3 rad/s，比速度方向的实际变化（约 5 rad/s）慢，平滑方向会滞后 20–30°。现在连续层改为 4 邻居周期性 Catmull-Rom（45° 锚点 C1，360° 无接缝），Lab 覆盖 `MaxDirectionRateRadPerSec=4.5`、`DirectionRateGain=0`、`MaxDirectionRateLimitRadPerSec=10`。新增 `--keyboard-8way-probe`：W→WA→W→WD 全程连续层激活、无过渡重开、最大方向夹角 0.185 rad、关节步长 0.071 m；CTest 为 `CBLAnimationLabKeyboard8WayProbe`。`AnimationRuntime.ContinuousDirectionBlendIsC1AtAnchors` 用非均匀标记值验证 45° 锚点平移与旋转的左右导数连续且非零，防止退回两段混合。

## 2026-11 前向预测

**症状**：查询轨迹只有 0.2/0.4/0.6 s 三段，末端可见距离约 0.72 m；预测只看速度/转向限速，不看障碍物与地形。
Lab 关闭 velocity steering 后速度方向瞬间对齐 wish，整条轨迹永远是直线。面对 2.4 m 墙、0.45 m 台阶或 50° 斜坡时
轨迹整条穿过几何体，搜索继续匹配 Walk；身体被移动壳停住后动画仍在原地踏步。12° 坡上轨迹画在 y≈0 的平面，
直接埋进坡体；角色顶到 50° 坡脚时胶囊前半也会插进坡面。

**方案**：

- 轨迹扩到 6 段 0.2–1.2 s，数据库特征 36 → 57 维（39 基础 + 18 环境），`.cblmm` 版本升到 2；采样时刻随数据库序列化。
- **目标驱动曲线**（参考 O3DE `TrajectoryQuery`）：从当前速度方向按 `PositionBias=2` 的曲线弯向 wish，
  1.2 s 末段对准目标；与当前方向夹角 > 120° 时保持直线，S 后撤不会绕半圆。朝向特征仍按 `ControlYaw`
  以 `FacingBias=6` 收敛。
- **地形回调** `TrajectoryGroundProbe`：每子步向下 trace 场景，返回高度/法线。陡于 `MaxWalkableSlopeCos`
  的上坡只保留沿坡缘分量；可行走坡让脚底跟坡面抬升；高于台阶高的三角面按墙处理；采样点记录
  `SampleHeights`，调试绘制贴地形而不是埋进坡体。
- **前缘截断**：只探中心时角色会顶到坡脚、胶囊前半插进坡面。移动壳 `StickToGround` 与预测器都在运动方向
  `RadiusMeters` 处再探一次，陡坡前提前停（slope50 endX=5.717 vs 坡脚 6.00）；被挡后查询走 Idle。
- **坡体侧面**：`SurfaceHitKind` 区分地面/盒体/三角面，前缘探针发现**三角面顶面**高于台阶高时按墙截断
  （整步退回），不再从坡的侧缘穿进去；盒体顶面仍交给 AABB，避免破坏贴墙滑动。
- 盒体仍是圆 vs AABB collide-and-slide；迎面被挡死（自由 − 实际 > 0.2 m、末速 < 0.3 m/s）且 predicted < 0.10 m
  时查询改走 Idle-only 并清掉 Locomotion。调试绘制把接触段画红、首次接触点加竖线，标题显示
  `pred free/slide/blocked`。
- 长时程外推从数据库最后两段的时刻/间隔派生，不再硬编码 0.8/1.0/1.2 s。

**实测**（`--prediction-probe --scene course`）：

| 场景 | 读数 |
|---|---|
| 开阔地 | lastTime=1.20 s，predicted=1.440 m（旧 0.6 s 上限 0.72 m），contact=0 |
| 正对墙 | predicted=0.000 m，free=1.320 m，contact=150/150 tick，headOn=1，overshoot=0.000 m，idleFlag=105，idleClip=105，endX=9.700（面 9.70） |
| 贴墙 W+D | contact=162/180，exit=0.85 m/s，walk=180，Δz=2.47 m，overshoot=0.000，headOn=0 |
| 台阶 | 0.15/0.25 m 低台阶 contact=0；0.45 m 台阶 headOn=1，predicted=0.000，endX=13.400（面 13.40） |
| 50° 斜坡 | contact=221，headOn=1，predicted=0.000，overshoot=0.000，idle=154，endX=5.717（坡脚 6.00，前缘停 0.28 m） |
| 12° 斜坡 | contact=0，headOn=0，endX=8.690，sampleH=0.64（采样贴坡抬升） |
| 坡体侧面 | contact=240，headOn=1，endZ=3.098（侧缘 3.40，中心停 0.30 m），idle=230 |
| W→A 转向 | 直行 baseline=0.000 rad，切换后 peak≈0.398 rad（有界短弧，不再是瞬时 90° 折角） |

**回归**：39 项 animation CTest（含 `CBLAnimationLabPredictionProbe`）、全量 590 项 CTest 在 MSVC 与 clang-cl 下全通过；
录制的轨迹列随 `TrajectorySampleCount` 动态生成，6 段 CSV 可被 `--record-selftest` 重新解析并 0 mismatch 重放。
合成 3552 帧基准（`CBLAnimationBench`）：普通搜索 84.5–87.5 µs、长时程 1.26–1.31 ms、数据库构建 0.65–0.68 ms。

**边界**：不做绕行避障或导航；预测是目标驱动曲线 + 地形探针，不是完整胶囊物理模拟；地形只处理“向下可命中的
地面/坡面”，坡体侧面靠三角面顶面的高度差截断，悬挑/天花板依赖盒体代理；场景盒体超过 64 个时只取遍历顺序的前 64 个；
贴墙时仍播平地 Walk 片段，脚会与墙相交（UAL 没有 wall-slide 片段）。
