# Demo

`CBLDemo` 是 SDL3 + OpenGL 3.3 的 3D 测试场景，也是**唯一**的 Demo 可执行文件。默认模式是
**融合档**：动画 Lab 的呈现、Motion Matching 运行时与 CBL 内核位移层。动画 Lab 与物理 Lab
是同一个 Demo 的子集，由 `--mode` 选择。

| 模式 | 启动 | 内容 |
|---|---|---|
| 融合（默认） | `Build\cbl.bat -Task run` | 动画 Lab + MM + 内核位移：发力驱动位移、表面表（μ_s/μ_k/ρ）、§13.6 滑移门禁；默认课程地形 |
| `animation` | `Build\cbl.bat -Task run -Mode animation` | 纯动画子集：UAL 角色、MM、奔跑、显示层接地、探针、录制回放；位移走输入积分，不启动内核角色 |
| `physics` | `Build\cbl.bat -Task run -Mode physics` | 纯物理子集：胶囊代理、接触求解；追加 `--headless` 走固定脚本 CLI |

> 方向动画说明：UAL1 只有前向 in-place 片段。方向补丁资产 `Demo/Assets/AIAnimationLibrary` 已移除，
> Demo 不再探测或加载补充资产；缺失的 Walk 方向由 `MotionAdapter` 在内存中生成运行时占位，
> Turn 仍由运行时程序化生成。这些占位只用于验证 8 向搜索、RequiredTags 转身和过渡，不是动捕质量。

`Build\cbl.bat -Task run` 默认 detached 启动；设置 `CBL_RUN_DEMO_WAIT=1` 可同步运行并传播退出码
（本地验收/CI 用）。`-Check` 跑无窗口探针并渲染一张截图，失败时返回非零码。

## 运行

~~~cmd
Build\cbl.bat -Task run
Build\cbl.bat -Task run -Mode animation --headless --frames 10
Build\cbl.bat -Task run -Mode physics --headless --frames 600
Build\out\dev\Demo\CBLDemo.exe --contact-probe --scene full
~~~

## 控制

| 输入 | 轨道模式 | 自由模式 |
|---|---|---|
| 左/右键拖动 | 环绕目标 | 自由看 |
| 中键拖动 | 平移目标 | — |
| 滚轮 | 缩放 | 调速 |
| `W/A/S/D` | 驱动角色 | 前后左右平移 |
| `Q/E` | — | 下降/上升 |
| `Shift` | 奔跑（融合档 / 动画子集） | 加速 |
| `F1` | 显示 / 隐藏调试面板 | 同左 |
| `F2` | 收起 / 展开调试面板 | 同左 |
| `F3` | 中文 / English | 同左 |
| `F4` | 恢复调试默认 | 同左 |
| `F5` | 接触驱动 ↔ 非物理位移 | 同左 |
| `F6` / `F7` / `F8` | 骨骼 / MM 曲线 / 胶囊体 | 同左 |
| `Esc` | **收起调试面板，不退出** | **收起调试面板，不退出** |
| `Ctrl+Q` | 退出 | 退出 |

面板可见时鼠标使用绝对模式：在 3D 视图里按住左/右键拖动才旋转轨道相机，面板区域不响应；
隐藏面板后回到相对模式。`Esc` 从不直接退出进程；退出用 `Ctrl+Q` 或关窗。

## 调试面板

交互运行默认打开面板，包含四个页签：选项（叠加层 + 物理/非物理开关）、动画（逐片段
逐腿推进力/前摇/后摇/发力方向/制动/滑移门限）、性能（分段耗时 + 折线图）、物理与脚部（物理校验、
逐腿滑移门限、逐脚接触/接地）。完整说明见 [DebugUi.md](DebugUi.md)。

`--screenshot` 默认不盖面板（文档截图保持干净）；加 `--debug-ui` 强制打开。
`--debug-page` / `--debug-language` / `--debug-collapsed` 只决定启动状态。

## 融合档参数

| 参数 | 含义 |
|---|---|
| `--contact` / `--no-contact` | 开启 / 关闭内核位移（`--no-contact` 等价于纯动画子集的位移壳） |
| `--contact-probe` | 融合位移门禁：接地门控、地形摩擦 A/B、脚滑 |
| `--fused-terrain-probe` | 融合位移地形门禁：坡面高度跟随（无高度极限环）、楼梯上/下、陡坡与墙阻挡 |
| `--no-ground-follow` | A/B：关掉身体地面跟随，退回"胶囊底部球面决定身体高度"（坡上悬空 + 台阶被踢面棱挤住） |
| `--no-contact-gating` | A/B：不按支撑相门控主动冲量（牵引预算仍然生效） |
| `--no-material-friction` | A/B：材质 μ 统一为设计牵引，只保留几何 |
| `--slip-governor` / `--no-slip-governor` | A/B：防滑调速器开关（默认关闭，会把步幅本身压小） |
| `--foot-lock` / `--no-foot-lock` | A/B：运行时脚锁开关（默认关闭；接触驱动下 IK 只会拉腿） |
| `--secondary-foot-lock` | A/B：显示层双支撑副脚锚点（默认关闭；减速时会拉腿） |
| `--no-turn-pivot` | A/B：关闭移动相机转向的支撑脚 pivot 锁（默认开启） |
| `--contact-impulse` | 实验：踝锚定脚锁约束冲量（不加速度上限） |
| `--replay-visual` | 回放可视化：按记录逐帧重放姿态与相机 |
| `--auto-turn` | 演示：相机固定在身体侧向 90°，观察 turn 片段 |
| `--jog-backward-probe` | 探针：Jog 后退方向的片段选择与速度门禁 |
| `--speed-slip-probe` | 探针：步幅速度与身体速度/脚滑一致性 |
| `--enter-probe` | 门禁：Idle 起步的 Enter 蓄力、片段推进与 Enter→Loop 交接 |
| `--key-brake-probe` | 门禁：只用移动键换向的制动减速度、急停与反向防滑 |
| `--camera-turn-probe` | 门禁：按住方向转视角的速度保持、支撑脚滑移、pivot 与 Lean 混合 |
| `--prediction-track-probe` | 门禁：MM 前向预测（青色曲线）与 0.2–1.2 s 后实际位移的一致性 |
| `--direction-prediction-probe` | 门禁：WASD 换向直线预测、转视角圆弧预测与快甩限幅 |
| `--brake-foot-probe` | 门禁：制动收尾的显示姿态加速度、种植脚与副脚锚点拉伸 |
| `--side-drive-probe` | 门禁：侧移奔跑的加速必须落在主发力脚的支撑相 |
| `--run-steer-probe` | 门禁：W↔WA↔WD 奔跑中换向必须逐步转向，不能先停到 Idle |
| `--hardcut-probe` | 门禁：片段切换那一 tick 必须有活动过渡（Idle 起步 + 走/跑/停生命周期） |
| `--help` | 打印全部选项 |
| `--trace-contact` | 逐 tick 打印接触、牵引预算、请求/实际加速度、滑移与内核步耗时 |
| `--trace-coupling` | 逐 tick 打印协同层对账：模式、根残差、姿态偏移、高度请求、事件位 |
| `--trace-mm` | 逐 tick 打印 Motion Matching：片段/帧、代价、评估帧数、搜索耗时、过渡权重、双脚相位/脚锁/释放原因、质量标记、权威仲裁的 accepted/rejected/冲突位、连续方向混合角（`ba`）；`--camera-turn-probe` 下追加 `CAMTURN_TICK`（速度/朝向/速度方向转速/Lean/pivot/步幅请求） |
| `--trace-timing` | 每 120 tick 打印分段耗时：移动（内核步）/查询/运行时/姿态/接地/接触/总计 |
| `--debug-ui` / `--no-debug-ui` | 强制显示/隐藏调试面板；交互默认显示，`--screenshot` 默认隐藏 |
| `--debug-page options\|animation\|performance\|physics` | 启动页签 |
| `--debug-language zh\|en` | 启动语言 |
| `--debug-collapsed` | 启动时收起面板 |
| `--scene flat\|full\|course` | 场景；交互默认 course，探针默认 flat |
| `--spawn X,Z` | 出生点 |
| `--rm` | 使用 RM 资产；融合档下位移仍由内核接管，RM 只影响片段与姿态 |
| `--no-foot-grounding` | 关掉显示层坡面/台阶修正 |
| `--fixed-dt` / `--frames` / `--headless` / `--hidden` / `--screenshot` | 运行控制 |

完整参数表（连续层、转身、探针开关等）见 [Testing/AnimationLab.md](../Testing/AnimationLab.md)。

## 调试图层

| 名称 | 内容 |
|---|---|
| 骨骼 / 关节十字 / 身体轴 | 显示姿态骨骼线、关节标记与模型轴 |
| 胶囊体预览 | 与内核半高/半径同口径的线框胶囊 |
| MM 预测曲线 / 候选轨迹 | 查询轨迹与选中候选的未来轨迹 |
| 脚部接地探针 | 鞋底 → 接触点、支撑面与法线 |
| 脚部接地贴花 | 支撑平面上的脚印矩形与同心环 |
| 接地调试箭头 | 脚底 → IK 目标、目标 → 支撑面 |
| 接触法线 / 接触点 | 内核逐脚支撑法线与接触点 |

这些是宿主侧绘制内容，不是命令行开关；由调试面板的“叠加显示”页控制（见
[DebugUi.md](DebugUi.md)）。

## 场景

| 地形 | 用途 |
|---|---|
| 四材质带（full） | 摩擦 A/B：沥青 0.90 / 湿草 0.55 / 沙地 0.40 / 冰面 0.12 |
| 六级台阶 | 上台阶、逐脚探针 |
| 斜坡 | 坡度、重力切向、接地重基 |
| 矮墙/柱 | 跨步、避障 |
| 高台 | 落地吸收 |
| 窄梁 | 平衡约束 |

融合档与动画子集另有课程地形（`--scene course`：墙、低障碍、楼梯、坡、高台、窄梁），
布局与探针读数见 [Testing/AnimationLab.md](../Testing/AnimationLab.md)。

## 构建布局

所有模式共用一个 `CBLDemo` 目标与一份宿主支撑库 `CBLDemoKit`（窗口、OpenGL 封装、渲染器、
场景、调试绘制），定义在 `Demo/CMakeLists.txt`。`CBLDemoKit` **不链接**内核/动画层；
对应的构建期断言由 `CBLDemoKit` 与 `CBL::PhysicsLabCore` 承担。

| 目标 | 链接 | 内容 |
|---|---|---|
| `CBLDemoKit` | SDL3 / glad / ImGui / glm | 窗口、截图、DebugDraw、Render/*、Scene/* |
| `CBLDemo` | Kit + Host + Animation + PhysicsLabCore | 融合 / 动画 / 物理 |

## 当前实现

- **融合档单帧顺序**：输入 → 意图步幅 → 支撑相门控 → 力拆分（T/R/F_body）→ 内核步 →
  同步 → 动画查询/求值 → 显示层接地 → §13.6 采样 → 下一 tick 的探针偏移。内核先写状态，
  动画读同一 tick 的状态；接触读数是上一 tick 的（1 tick 闩锁），与
  [FramePipeline](../Architecture/FramePipeline.md) 一致。
- **发力（法向 / 切向分解）**：主动力门控用内核确认的接触（跑步的 authored 支撑帧很短，不能把接触帧的主动力关掉）。**平地**逐接触点按 `N_k` 份额分 `F_req`；粘着 `T = min(F_req, μ_s·N)`，打滑
  `T = μ_k·N` 且多出的 `F_slip` 进腿；`R = ρ·N`；`F_body = max(0, T−R)`，
  `a_req` 被 `F_body/m` 封顶。**上下坡**（规范 §9.4.1）：身体支撑面法线 `n` 与水平意图在切平面上的投影 `t`
  构成标架；伺服目标改成**沿坡速率**，`a_t = a_servo + g·t_z`。前馈不乘蓄力；分配前按
  `0.98·μ_s·ΣN_k/m` 封顶、逐点再按转移后的 `μ_s·N_k` 封顶。预算的 `LoadShare` 会把体重分给
  摆动脚 / 包含层胶囊，宿主要把未发力接触的 `N_k` 份额按比例**转移**给支撑脚，否则单支撑时
  静摩擦锥只有半个体重。authored Support 与几何接触错开的换步帧只施加前馈、不推进。碰撞、重力、摩擦与最终位置仍由内核写。查询速度与预测轨迹
  用**意图速度**：否则低牵引地面上 MM 会掉进 Idle，腿停、摩擦把身体刹死。速度伺服是
  比例 + 死区（0.18 s / 0.02 m/s），请求速度在内核档为开环 `wish × GaitSpeed`：旧的
  `误差/dt` bang-bang 会让侧移身体速度每帧在 0.55↔0.62 m/s 之间翻，整身和播放率一起抖。
  主动冲量按**步态支撑相**门控：起步/反向蓄力期间，进入 Support 的第一帧只落脚、
  不发力；移动输入保持 0.10 s 内 smoothstep 蓄力（方向归零/制动清零），冲量只分给
  `Stance` 探针；
  摆动脚擦地也不推进。表面速度同样只给支撑脚，非支撑脚跟随身体（请求为 0 时静止），脚没踩实不会
  被传送带拖走。每条腿的净推进力在 `LabFootContact.BodyForceNewtons`。地面跟随把身体抬上坡 /
  台阶的势能功（`m·g·Δh`）记在 `DemoGroundState::SupportLiftWorkJoules`；水平位移后还会从脚底上方 2 m 下探一次，命中斜面且高于脚底一级台阶时拒绝该步并清水平速度（坡体内部兜底）；身体速度只做法向约束
  `v ← v − min(0, v·n)·n`，**不做** maintain-speed 归一化。
  键盘换向先经过一层**局部方向去抖**：纯按下换向立即采纳；松键引起的候选方向稳定
  40 ms 才生效；全松后保留 100 ms 土狼方向。>=90° 的换向在方向层直接切目标并起
  0.18–0.35 s 过渡（不扫过中间八向）。**急停保持段**：反向输入（W↔S、A↔D）先进入
  零请求保持段（走路 0.10 s、奔跑 0.30 s），期间只制动、不推新方向；奔跑保持段临时
  播 Walk（支撑相占空比 55–70%，Jog 只有 12–14%，腾空段没有接触脚），并在保持段
  第一个 tick 取消过渡、立即搜索 Walk，不等 10 Hz 搜索。保持段结束后按新 wish 发力。
  过渡期间即使混合相位把两只脚判成 Swing，只要几何接触仍在，也允许接触脚发力。
  **腿部制动通道 μ_b**：主动推进只能沿合速度误差方向发力，换向/急停需要的反向分量
  被地形牵引（μ_k·N）卡住。内核在 `Intent.Braking`、速度方向误差 >0.35 rad 或
  反向/碰撞制动时，按 `μ_b·N`（`BrakeCoefficient=0.70`）沿旧速度方向补一份强制冲量，
  上限是“本 tick 能把速度吃光”和伺服所需减速度。实测峰值减速度：走路 A→D 1.23 g、
  W→S 1.51 g；奔跑 W→S 1.60 g，5.5 m/s 在 43 tick 内停住（旧实现只刹到 2.8 m/s
  就掉头）。
  纯 S 时宿主把候选锁到 `Walk/Jog | Loop | Backward` 并排除 `Bwd_L/Bwd_R`，搜索直接
  选 cardinal Bwd，避免先过渡到斜向再二次切 Bwd。方向层**没有通用推进前摇**：首次
  起步和 45°/90° 换向当帧进入 Walk；旧版 0.08 s 前摇会让身体先停住、腿在旧方向
  慢放，起步种植脚速度升到 1.29 m/s。
  **起跑（Jog_Enter）**：蓄力期间只锁位移、不冻结动画。旧实现 `SetPaused` 把 Enter
  片段停 0.2 s，蓄力结束才开始播 → 身体先动、动画还在蓄力。现在片段在 Idle 起步
  当帧钉到对应方向的 Enter 首帧（W 用 `Jog_Enter`，W+A/W+D 用 45° 版本），片段时间
  走到 0.20 s（authored 蓄力）那一帧开始加速；阶段进度按**当前选中的** Enter 片段
  闭合（对角是另外两条资产片段，旧逻辑认不出、只能等 +0.25 s 兜底），提前一帧切
  Loop 并立即搜索，末帧不再被钉住。**只有向前起跑**有 authored Enter：纯侧移
  （A/D）与后退（S、A+S、D+S）的前向分量不足 `EnterMinForwardCosine=0.55`，直接
  从对应 8 向循环起步——否则会播一条正向前蹬的起跑，身体却横移/后退，起步的
  发力腿和动画对不上。`--enter-probe` 是这条路径的门禁。补充包只对齐**偏航**：逐帧把
  Sprint_Enter 绕世界 Y 转到目标 Loop 首帧的朝向，保留 authored 的俯仰/侧倾。旧实现
  钉住骨盆的完整旋转，把 Jog 首帧 5.5° 的步态侧倾写进直立的起手姿势，第一帧整身右倾
  （探针 `lean=+5.2deg`，现在 0.0°）。
  奔跑与走路共用同一套反向逻辑；90° 的 WA/WD 换向继续按 Run 8 向混合转向。
  快速连按 W/S（SWSW）保持 Walk 与连续方向层，不再切 Idle。**MM 方向过渡固定 1×**：
  旧实现用旧主片段 authored / 新 GaitTarget 补偿，W→S 时会瞬间升到 1.84×；现在按
  authored 速率播完整个 0.2–0.35 s 过渡，身体速度只由接触力改变。Backward 循环内
  搜索的“同片段帧修正”不再起第二次 inertialization：旧逻辑在 21 tick 冷却后会把腿
  从当前相位再过渡到另一个相位，这正是 W→S 的第二次瞬移。
- **奔跑换向**：`UpdateMovementBlocked` 的沿 wish 投影在 90°/180° 换向时会短暂接近 0；
  现在 >60° 换向给 `BlockGraceSeconds`，并在速度方向仍偏离 wish 时续期，对齐后才
  累计 Blocked。更根本的是 `Blocked` 现在要求 `ResolveHorizontalCollisions`
  真的发生碰撞；融合档内核不跑场景水平解算，直接传 false，平地换向不再误判。
  Blocked/headOnBlocked 还要求速度 <0.20 m/s 才切 Idle。实际录制中
  `Idle_Loop` 从 215 tick 降到开头 17 tick，中段 Idle 区间消失。
- **脚滑**：§13.6 的代码累计位移 / **支撑脚鞋底动画行程**，每秒 ±5%；Walk 正向前进实测 1.000、
  0 个窗口报警，八向探针 0.967–1.112。承重脚世界滑移均值 0.12 m/s（P95 0.80），
  主要是脚掌滚动与 toe-off。Run/Jog 固定 1×（侧移主发力脚支撑相除外），`SPRINT_SLIP` 只作诊断：≈5.5 m/s 巡航下
  authored 支撑脚行程大于身体速度，世界滑移约 2.9 m/s；这是“动画不随速度变慢”的代价，
  不再用播放率降速掩盖。运行时脚锁默认关闭：它把残差吸成腿拉伸（显示姿态加速度 285 m/s²），
  不解决根因。**显示层双支撑副脚锚点也默认关闭**（`--secondary-foot-lock` 才开）：
  减速/收跑时身体相对脚要移动 0.1–0.3 m，锚点把腿拉长、释放时整条腿弹回
  （实测显示姿态关节加速度 170–460 m/s²，运行时动画本身只有 20）。开启时锚点带
  `BreakDistance=0.18 m` 断裂判据，断裂那一帧把渐出槽贴到当前脚位，不再把脚往旧
  锚点拉，并在渐出完成前不重锚同一只脚。
- **动画**：从 UAL1/UAL2 采样骨架与片段构建 `Anim::MotionDatabase`，`MotionRuntime`
  做 30 Hz 搜索与 60 Hz 姿态求值；查询轨迹 6 段 0.2–1.2 s，融合档用内核支撑平面。
  WASD 直接换向的目标固定，速度方向按 `PredictionTurnRateRadPerSec` 有界收敛（已对齐时仍是直线）。
  转视角时预测是**目标驱动曲线**：目标方向取**状态意图** `Movement.Steering`（移动层已把输入
  解析成视角坐标系下的世界方向：W → 视角方向，A → 相对视角向左；不是限速后的控制帧——
  控制帧只是中间量，慢速对视角时会落后 1 rad 以上），
  速度方向从当前方向按可达转速收敛到它，**到达后沿瞄准方向直行**。可达转速取三者的较大者：速度方向的实际转速（0.20 s 低通）、“身体领先
  速度的差角 × `PredictionLeadRatePerRadian`”、Walk/低速大角度时的身体转速，再按
  `PredictionTurnRate` 限幅。这样"视角转 45° 就停手"的预测是一段短弧后直线，而不是把当前
  转速外推到 1.2 s 画成一个圈。视角/意图与当前速度夹角超过 120° 时按"掉头保持直线"
  处理（不拿反向的视角当目标，避免搜索去匹配倒退步态）。实测（`--prediction-track-probe`，
  转视角后停手）：walk 0.01 m、walk 4 rad/s 快甩 0.01 m、run 转视角 0.03 m、4 rad/s 急甩 0.21 m。
- **逐动作速度**：Walk 用峰峰行程/周期（侧移 0.58、正向 1.07 m/s）；Run/Jog 有腾空相，改用**支撑相鞋底速度的中位数**（Jog 正向 ≈5.5、后向 ≈4.7、斜后 ≈3.6、侧移 ≈2.6/3.0 m/s）。零滑步要求支撑相内身体速度等于鞋底后扫速度，峰峰行程会把跑步速度算成一半。
- **播放率**：Walk 仍按 `bodySpeed / authored` 距离匹配，连续层主片段与目标方向不一致时用 `MotionQuery.TimeScale = 主片段 authored / GaitTarget` 抵消；`PlaybackAlign`（0.80–1.35、支撑脚接触速度、3/s 低通）吸收脚掌滚动残差。Walk 的播放率仍随实际速度收放。**上下坡例外**：`PlaybackSpeedMps` 直接取**实际水平速度**，不跟 `GaitSpeed`。坡上身体被静摩擦锥与重力前馈压成慢加速曲线，若腿仍按 1.07 的 authore 步频播，支撑脚会被身体拖着滑；改后 32° walk 的播放率从约 1.15 降到 0.76，动画随发力变慢。坡上同时关闭 `walkContact` 的 foot-model 横向表面速度，避免 8 向片段的横向脚速被当成地面运动、把身体推离坡线。
  **Run/Jog 例外**：平地上宿主在 `MotionQuery.PlaybackRateOverride = 1.0` 时，运行时直接按 authored 1× 推进片段，跳过距离匹配与 `TimeScale`。因此加速、减速、制动、低牵引滑动都不会让腿变慢/变快；身体速度只决定位移。检测依据是当前片段标签（Jog/Run/RunEnter/RunExit/SprintEnter/SprintExit）或 Sprint 意图，覆盖收跑/制动期仍播 Jog 的帧。**坡上 Run/Jog**：巡航仍是 authored 1×，只有**起步段**重定时（`ratio = |v_h|/GaitTarget`，0.55–1.0×，smoothstep 在 0.75→1.00 之间回到 1×）；`GroundingConfig::EarlySlopeContact` 让摆动脚首次接地即锚定（`SlopeEarlyAnchorRateMps=20`），`LabKernel` 把 `KernelTouched` 的几何接触算支撑相；坡上切平面伺服取**输入意图**（不用被锚住的脚的残差），动态支撑载荷按 `m·g/duty`（`RunSlopeLoadScale=1.0` = 纯物理口径）。
  **侧移 Jog 目标速度**：左右动画是交叉发力，主发力脚（左移左腿、右移右腿）支撑时副腿悬空。`FillDirectionalSpeeds` 从每个侧移片段的 `MotionFrame.Feet[].VelocityLocal` 取主脚支撑相速度，写成侧移目标速度（`Jog_Left≈2.59`、`Jog_Right≈2.97`，再统一钳到前跑 2.81 m/s，避免侧移跑得比前跑快），动画仍按 authored 1× 播放；不对副腿做脚锁或重定时，避免接地抖动。`SPRINT_SIDE` 门禁主发力脚滑移均值 <0.40 / 峰值 <0.90 m/s。
- **相机转向 / Turn-in-Place（Lean 快速转向）**：奔跑中按住方向转视角时**不降速**
  （速度保持 authored 5.4–5.5 m/s、播放率恒 1×）。5.5 m/s 下接触预算只允许 0.64 rad/s
  （8.6 m 半径），而 90°/0.6 s 需要 14 m/s² 横向加速度——12–14% 的支撑占空比给不出。因此
  相机转向期间走 **Lean 前导**：控制帧、身体与 8 向方向层按 `RunCameraTurnRateRadPerSec`
  （2.5 rad/s）快速拧向视角，内核把水平速度按身体朝向**同步旋转**（保持速度大小、每 tick
  上限同一转速），由 `Jog_Fwd_LeanL/R` 的倾角承接观感；只在用户主动转视角（`|ViewYawRate|>0.4`
  或视角差角 >0.20 rad）时启用，其余情况仍完全由接触预算支配。**支撑脚 pivot 锁**把承重脚
  锚在世界里（落地当 tick 就锚；权重 0.90、断裂距离 0.22 m、渐入 0.04 s），身体绕它转；
  只对**前向为主**的转弯生效（横移时行进方向在侧面，钉住承重脚只会把腿拉长再弹回），
  断裂释放把锚点贴到当前显示目标而不是 pose（消除释放那一帧的腿部瞬移）。`--no-turn-pivot` 可关。Turn-in-Place 的 Lean 权重有两个来源、取大者：身体偏航速率与
  **转向需求**（镜头角速度/视角差角 × 速度 ÷ 腿部牵引），运行时不压回 0、只对 Run 混合生效。
  冲刺键位换向的 Lean 权重来自状态意图与速度的夹角（见下）；Walk 的相机转向仍按
  `min(TurnDirectionTractionMps2/v, v/0.60)`（1.8 rad/s）。
  **冲刺键位换向**（Shift+W 时按 A/D → WA/WD）用同一套 Lean 快速转向：状态意图的
  `FastTurn` 在“冲刺 + 前向输入 + 行进方向差 > 0.12 rad”时返回真，内核把速度按 2.5 rad/s
  转向、方向层同步追步幅、Lean 权重按状态意图与速度夹角压下去（左右方向取差角符号）。
  实测 W→WA 转向 1.8 s → 0.23 s、stride 夹角 0.78 → 0.15 rad、p95 滑移 0.42 → 0.16 m/s；
  W→WD 对称，Lean 0.59–0.62。键位换向不启用支撑脚 pivot：身体不绕脚转，锚定只会把脚
  钉住再弹回。
  `--camera-turn-probe` 的门禁（1.5/4/10 rad/s 与 90° 鼠标急转）：奔跑速度 5.40–5.51 m/s、
  播放率恒 1.00、转速 1.5–2.5 rad/s、Lean 0.90–1.00、身体-速度夹角 ≤0.05 rad、支撑脚
  横向速度 0.06–0.12 m/s、驱动脚滑移 P95 0.14–0.22 m/s；走路 1.8 rad/s、横向 ≤0.57。
- **移动键换向**：W↔WA↔WD、S↔SA↔SD 是“同一前进/后退方向上转个角度”，不是
  反向。旧实现里 90° 换向（WA→WD）会触发 0.30 s 零请求急停 + BrakeWalk，速度掉到
  0.7 m/s 再重新起步，看起来就是“先停到 Idle 再切”。现在只对**跨家族**的大角度
  切向（如 W→A）保留短急停；同家族转向不做零请求保持、也不预置速度上限——奔跑中
  方向层每秒最多转 `a_turn/v`（`TurnDirectionTractionMps2=3.5`，通过
  `MotionQuery.DirectionRateOverrideRadPerSec` 下发），步幅方向跟得上身体速度，
  身体带着速度逐步转过去。连续方向层对 90° 换向也改为扫过去（`SnapAngleRadians`
  90°→110°），只有明显反向（A↔D、W↔S）才直切。
  `--run-steer-probe`：WA→WD 最低速 3.09 m/s（旧 0.74），不出现 Idle/Enter/Walk 片段。
  方向层速率 = `TurnDirectionTractionMps2 / v`（默认 3.5 → 5 m/s 下 0.7 rad/s，45° 约
  1.8 s、90° 约 2.2 s），这就是 CBL 接触预算允许的上限（跑步支撑相占空比 12–14%、
  μ≈1.2 → 峰值 ~3–4 m/s²）。想要更快的转向只能靠**刹车降速**（物理上唯一的动能
  转移途径），不能靠 `--stride-lock`：锁速会把速度方向直接写成步幅方向，绕开接触
  冲量预算（把 `TurnDirectionTractionMps2` 调到 16 能做出 0.43 s 的 90°，但那是
  浮空转向，不符合 CBL 物理）。锁速保留为非物理 A/B 项，默认关闭。
- **侧移发力**：UAL 的侧移 Jog 是交叉发力（左移左腿、右移右腿）。加速段与片段
  过渡期（含刚刹停的 0.30 s 释放窗口），主动冲量只由**主发力脚**承担，主发力脚由
  局部 wish 的左右决定、不看当前片段相位（过渡期旧片段的支撑相还指着旧方向）。
  实测反向侧移从 89% 对齐提升到 100%（`--side-drive-probe`）。
- **奔跑收跑**：`SprintAccelerationMps2=10`、`SprintDecelerationMps2=18`，奔跑反向急停保持 `SprintBrakeSeconds=0.30`（走路 0.10）。速度跌破 0.80 m/s 时暂时退回 Walk，恢复到 0.50 m/s 以上再进 Run；Run/Jog 前向/反向固定 1×，收跑只切换片段/速度，不再把播放率压到 0.2×。反向急停保持段是唯一例外：这一段交给距离匹配按实际速度收放播放率；相机转向不刹车、也不改播放率。
- **奔跑**：Shift+移动 是奔跑，UAL 的 8 个 Jog 循环手动绑定为 Run 并走连续 8 向混合；
  Run/Jog 起止片段存在就播放，UAL 没有则用循环 + 加速斜坡。Sprint 动画已从 Lab 的数据库
  与播放路径移除，源 GLB 保留。
- glTF 动画只接受 `LINEAR` 插值的采样器：加载器会跳过 `STEP` / `CUBICSPLINE` 通道并在 stderr
  报一次。播放端一律按平移/缩放 lerp、旋转 slerp 取值；要支持这两种插值，需要在
  `AnimationChannel` 里带上插值模式并在采样处分支。
- 内容限制与调参项见 [AnimationRuntime.md](AnimationRuntime.md)。
