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
| `F` | 跟随轨道 -> 固定轨道 -> 自由 | 自由 -> 跟随轨道 -> 固定轨道 |
| `Esc` | 退出 | 退出 |

三个状态构成一个循环；长按 F 的键盘自动重复已被过滤，不会在一帧内跳过多档。

## 融合档参数

| 参数 | 含义 |
|---|---|
| `--contact` / `--no-contact` | 开启 / 关闭内核位移（`--no-contact` 等价于纯动画子集的位移壳） |
| `--contact-probe` | 融合位移门禁：接地门控、地形摩擦 A/B、脚滑 |
| `--no-contact-gating` | A/B：不按支撑相门控主动冲量（牵引预算仍然生效） |
| `--no-material-friction` | A/B：材质 μ 统一为设计牵引，只保留几何 |
| `--slip-governor` | A/B：打开防滑调速器（默认关闭，会把步幅本身压小） |
| `--foot-lock` | A/B：打开运行时脚锁（默认关闭；接触驱动下 IK 只会拉腿） |
| `--trace-contact` | 逐 tick 打印接触、牵引预算、请求/实际加速度、滑移与内核步耗时 |
| `--scene flat\|full\|course` | 场景；交互默认 course，探针默认 flat |
| `--spawn X,Z` | 出生点 |
| `--rm` | 使用 RM 资产；融合档下位移仍由内核接管，RM 只影响片段与姿态 |
| `--no-foot-grounding` | 关掉显示层坡面/台阶修正 |
| `--fixed-dt` / `--frames` / `--headless` / `--hidden` / `--screenshot` | 运行控制 |

完整参数表（连续层、转身、探针开关等）见 [Testing/AnimationLab.md](../Testing/AnimationLab.md)。

## 调试图层

| 名称 | 内容 |
|---|---|
| `skeleton` / `joints` / `axes` | 骨骼线、关节十字、关键节点轴 |
| `rays` / `probes` | 逐脚地面射线与命中点 |
| `collision` | 碰撞代理：青色查询半径、橙色物理盒 |
| `support` | 支撑法线与内核接触点 |
| `state` | 规范状态位置与轴 |
| `trails` | 脚部轨迹 |
| `mm` / `motion` | 查询轨迹与选中候选未来轨迹 |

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
- **发力**：主动力门控用内核确认的接触（跑步的 authored 支撑帧很短，不能把接触帧的主动力关掉）；逐接触点按 `N_k` 份额分 `F_req`；粘着 `T = min(F_req, μ_s·N)`，打滑
  `T = μ_k·N` 且多出的 `F_slip` 进腿；`R = ρ·N`；`F_body = max(0, T−R)`，
  `a_req` 被 `F_body/m` 封顶。碰撞、重力、摩擦与最终位置仍由内核写。查询速度与预测轨迹
  用**意图速度**：否则低牵引地面上 MM 会掉进 Idle，腿停、摩擦把身体刹死。速度伺服是
  比例 + 死区（0.18 s / 0.02 m/s），请求速度在内核档为开环 `wish × GaitSpeed`：旧的
  `误差/dt` bang-bang 会让侧移身体速度每帧在 0.55↔0.62 m/s 之间翻，整身和播放率一起抖。
  主动冲量按**步态支撑相**门控：起步/反向蓄力期间，进入 Support 的第一帧只落脚、
  不发力；移动输入保持 0.10 s 内 smoothstep 蓄力（方向归零/制动清零），冲量只分给
  `Stance` 探针；
  摆动脚擦地也不推进。表面速度同样只给支撑脚，非支撑脚跟随身体（请求为 0 时静止），脚没踩实不会
  被传送带拖走。每条腿的净推进力在 `LabFootContact.BodyForceNewtons`；180° 反向先
  急停 0.10 s 再加速。
  键盘换向先经过一层**局部方向去抖**：纯按下换向立即采纳；松键引起的候选方向稳定
  40 ms 才生效；全松后保留 100 ms 土狼方向。>=90° 的换向在方向层直接切目标并起
  0.18 s 过渡（不扫过中间八向）。反向急停的保持段**每次反向都重置**：快速 A/D、W/S
  来回时请求速度持续为 0。方向层**没有通用推进前摇**：首次起步和 45°/90° 换向当帧进入
  Walk；旧版 0.08 s 前摇会让身体先停住、腿在旧方向慢放，起步种植脚速度升到 1.29 m/s。
  奔跑与走路共用同一套 >90° 反向急停和连续层，不再有冲刺专用的快速换向制动；90°
  的 WA/WD 换向继续按 Run 8 向混合转向。制动段保留 Jog 片段、步幅跟随身体实际速度，
  腿会按真实速度迈步刹车而不是冻住滑行。快速连按反向（DADADA/SWSW）保持 Walk 与连续方向层，
  不再切 Idle；制动期播放率直接取实际身体速度，并把距离匹配下限覆盖为 0，
  从满速线性降到 0；正常步态仍保留 0.2× 下限。这样有速度就播动画、没速度动画
  停住，不会在身体还移动时切站立姿势。
- **奔跑换向**：`UpdateMovementBlocked` 的沿 wish 投影在 90°/180° 换向时会短暂接近 0；
  现在 >60° 换向给 `BlockGraceSeconds`，并在速度方向仍偏离 wish 时续期，对齐后才
  累计 Blocked。更根本的是 `Blocked` 现在要求 `ResolveHorizontalCollisions`
  真的发生碰撞；融合档内核不跑场景水平解算，直接传 false，平地换向不再误判。
  Blocked/headOnBlocked 还要求速度 <0.20 m/s 才切 Idle。实际录制中
  `Idle_Loop` 从 215 tick 降到开头 17 tick，中段 Idle 区间消失。
- **脚滑**：§13.6 的代码累计位移 / **支撑脚鞋底动画行程**，每秒 ±5%；正向前进实测 1.000、
  0 个窗口报警，八向探针 0.967–1.112。承重脚世界滑移均值 0.12 m/s（P95 0.80），
  主要是脚掌滚动与 toe-off。前向 Run 另有 `SPRINT_SLIP` 门禁（`--sprint-probe`）：
  2.81 m/s 巡航的 §13.6 比值约 0.95、0 窗口报警、承重脚世界滑移均值 0.13 / P95 0.41 m/s。
  运行时脚锁默认关闭：它把残差吸成腿拉伸（显示姿态加速度 285 m/s²），不解决根因。
- **动画**：从 UAL1/UAL2 采样骨架与片段构建 `Anim::MotionDatabase`，`MotionRuntime`
  做 30 Hz 搜索与 60 Hz 姿态求值；查询轨迹 6 段 0.2–1.2 s，融合档用内核支撑平面。
  WASD 直接换向的目标固定，速度方向按 `PredictionTurnRateRadPerSec` 有界收敛（已对齐时仍是直线）；按住方向 + 转视角
  才按身体角速度把目标方向前推成圆弧。
- **逐动作速度**：Walk/Jog 每条八向片段按自身足部行程测速（侧移 0.58、正向 1.07、Jog 正向 2.81 / 左向 1.43 m/s）；移动目标速度按输入方向在表里插值，侧移不再用正向 1.1 m/s。Jog 仍是慢跑，不把支撑脚扫过的速度当成身体速度。
- **播放率**：连续层主片段可能仍是 Walk_Fwd（1.07），而本动作目标是侧移 0.58；`MotionQuery.TimeScale` 用主片段 authoring / GaitTarget 抵消，播放率保持 `bodySpeed / GaitTarget`，不会出现侧移动画被放缓。authored 速度按“2 × 足部峰峰值 / 周期”标定，支撑占空比高的片段会被高估（前向 1.075 对 0.94、侧移 0.583 对 0.52），所以 `PlaybackAlign` 对**所有方向**启用（0.80–1.35、支撑脚平均速度、3/s 低通）。距离匹配的钳位作用在**最终**播放率上（`body/authored` 先钳会截断跨方向混合）。播放率的速度源走 `MotionQuery.PlaybackSpeedMps`（宿主填独立积分的 `GaitSpeed`），搜索/方向混合仍读身体速度。制动期宿主把 `PlaybackSpeedMps` 设为实际身体速度，播放率随速度下降；速度 <0.20 m/s 后才切 Idle。
  **前向 Run 唯一例外**：只在前向（局部角 <20°）、有支撑脚且速度 >1 m/s 时，`TimeScale` 的分母从 `GaitTarget` 换成内核实测的 `SupportSpeed1x`（接触点速度 / 当前播放率）。支撑帧播放率降到 `bodySpeed / supportSpeed`，脚钉在世界里；腾空帧恢复 `bodySpeed / authored`，所以 2.81 m/s 的慢跑速度与步频都不变。Jog_Left/Jog_Right 不进入该分支，保持原有 1× authored 播放。
- **奔跑收跑**：`SprintAccelerationMps2=10`、`SprintDecelerationMps2=18`，奔跑反向用 `SprintBrakeSeconds=0.05`（走路仍 0.10）。速度跌破 0.80 m/s 时暂时退回 Walk，恢复到 0.50 m/s 以上再进 Run，避免 Jog 在 0.2× 播放率下长时间摆腿、支撑相迟迟不出现。
- **奔跑**：Shift+移动 是奔跑，UAL 的 8 个 Jog 循环手动绑定为 Run 并走连续 8 向混合；
  Run/Jog 起止片段存在就播放，UAL 没有则用循环 + 加速斜坡。Sprint 动画已从 Lab 的数据库
  与播放路径移除，源 GLB 保留。
- glTF 动画只接受 `LINEAR` 插值的采样器：加载器会跳过 `STEP` / `CUBICSPLINE` 通道并在 stderr
  报一次。播放端一律按平移/缩放 lerp、旋转 slerp 取值；要支持这两种插值，需要在
  `AnimationChannel` 里带上插值模式并在采样处分支。
- 内容限制与调参项见 [AnimationRuntime.md](AnimationRuntime.md)。
