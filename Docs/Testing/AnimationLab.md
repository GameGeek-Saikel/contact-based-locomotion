# 动画独立 Lab

## 定位

纯动画模式（`CBLDemo --mode animation`）是**经典 Motion Matching**展示 Lab：

- 加载 UAL1 角色资产，并在运行时把 `UAL2.glb` 的片段按节点名合并进同一骨架；
- 构建 41 个片段的数据库，当前约 3815 帧；
- 36 维特征（27 基础 + 9 环境）、AABB/BruteForce 搜索、Inertialization、Foot Lock；
- 查询姿态与最终输出姿态分离，脚锁不再污染下一次搜索；
- 不做 LMM、不做生成式动作，不使用方向补丁资产；
- 默认 `--mm`；`--no-mm` 回退到原来的硬切换状态机；
- 链接 `CBL::Animation`，但不链接 `CBL::Kernel`、`CBL::HostBackend`、`CBL::MotionCoupling`；
- 保留角色显示、平地场景、轨道相机，以及极简 WASD + C&S 移动壳。

它是展示壳，不是 CBLDemo 的替代品，也不承担动画质量验收。后续功能会在此壳上逐步加回。

## 运行

默认打开可视化窗口：

~~~cmd
pwsh -File Build/cbl.ps1 -Task run -Mode animation
~~~

headless 冒烟（不创建窗口）：

~~~cmd
pwsh -File Build/cbl.ps1 -Task run -Mode animation --headless --frames 10
~~~

指定模型或截图：

~~~cmd
pwsh -File Build/cbl.ps1 -Task run -Mode animation --model Demo/Assets/UniversalAnimationLibrary/UAL1.glb
pwsh -File Build/cbl.ps1 -Task run -Mode animation --frames 180 --hidden --screenshot animation-lab-idle.png
~~~

## 可视化控制

| 输入 | 作用 |
|---|---|
| W / S | 相机相对前进 / 后退（默认 8 向连续混合） |
| A / D | 相机相对左移 / 右移 |
| 手柄左摇杆 | 连续方向 + 模拟速度；驱动 8 段 Walk 无级混合（支持任意角度） |
| 移动鼠标 | 锁定光标旋转视角 |
| 滚轮 | 缩放 |
| F9 | 强制 flush 当前自动 CSV、刷新 summary，并把 CSV 绝对路径复制到剪贴板 |
| Esc | 退出（写 final summary；CSV 已实时落盘） |

启动后自动锁定光标；鼠标移动直接转动视角，角色朝向跟随视角。没有冲刺、跳跃、场景切换、暂停、单步或 HUD 控件。移动只用于驱动展示壳，不是完整移动系统。

## 输入录制与回放

- 可视化模式**从启动第一帧开始自动录制**，不再需要按 F9：CSV 逐 tick 写到 `Build/out/recordings/anim-lab-recording-<时间戳>.csv`，每 60 tick flush 一次；列包含 WASD、轨道相机角度/俯仰/距离/目标点、角色位置与朝向、速度与 wish、查询轨迹 3 个采样、当前片段、cost、blend。头部 `# automatic=1` 标记流式文件，`# continuous=0/1` 记录是否启用 8 段混合；`--replay` 会按该值恢复。旧日志没有该键，默认按单片段回放。
- 同目录的 `<csv>.summary.txt` 每 2 s 自动刷新一次，退出时写 final：片段分布、Walk_Bwd 帧、带前进输入却选 Bwd 的帧、Turn 帧、换片段次数、移动/过渡帧、body/view 最大夹角。直接把这个 summary 或 CSV 发出来即可。
- 启动时控制台打印 `ANIM_RECORDING` / `ANIM_RECORDING_SUMMARY` 绝对路径；标题显示 `REC`。**F9 只是可选**：强制 flush、刷新 summary 并复制 CSV 路径；Esc/关窗会写 final summary，CSV 在运行中已经落盘（杀进程也保留已写部分）。`--hidden` 的截图/自动测试不生成录制文件。
- `--replay PATH` 无窗口重放：按录制头里的资产与运行配置加载，恢复同一初始状态，逐 tick 设置相机与按键后调用真实 `TickLab()`。输出 `REPLAY_T`（换片段）、`REPLAY_MISMATCH`（片段不一致）、`REPLAY_SUMMARY`（tick/换片段/Walk_Bwd/Turn 帧数、最大 body-view 与 body-wish 夹角、末位置误差）和 `REPLAY_OK/FAIL`。
- 重放要求 `mismatches=0`；满足即说明这份日志的输入、相机与状态足以逐帧复现现场。CSV 首部是 `#` 元数据，列名是第二行，纯文本可直接复制或作为附件发送。
- **跨行为版本**回放旧日志会 `REPLAY_FAIL`（片段/末位置不同），这是行为已改变，不代表日志损坏；同一构建内录制→回放必须 0 mismatch。
- `--record-selftest` 依次执行“脚本输入 → 落盘 → 解析 → 重放”，作为录制链路的 CTest 回归。

## 画面

- 默认 Motion Matching + **原生 8 向 + 连续 Walk 混合**：搜索默认启用 UAL2 的 8 个原生方向 Walk（`Walk_Fwd`/`Fwd_L`/`L`/.../`Fwd_R`），主片段可以是原生对角；Walk 状态下的显示姿态再由这 8 段按局部速度方向插值，任意角度都有动画、方向段之间用 smoothstep。`--no-diagonal` 回退 4 cardinal 搜索，`--no-continuous` 回退单片段（纯原生 8 向硬切）；
- 前向预测参考 O3DE MotionMatching 的目标驱动曲线思路，按本项目的 `MotionQuery` 独立实现，未复制其源码；位置从当前速度方向按 `MovingTurnRateRadPerSec` 弯向 wish，朝向特征用**控制帧**（按角色角速度跟随视角）；不再直接外推相机相对的 `DesiredVelocity`；
- 切换默认使用 **inertialization**：target 从切换瞬间起全速播放，切换瞬间的显示姿态差作为偏移按 350 ms smoothstep 衰减（涉及 Turn 片段 200 ms、Idle→Walk 起步 180 ms）；旧 pose 取上一 tick 的 `FinalPose`，连续切换不跳变。`--crossfade` 可回退到旧的 350 ms source/target 双实例 crossfade 做 A/B；Lab 默认关闭通用脚锁与单脚 pivot 支撑锁；`--pivot-lock` 仅作为实验项；
- **连续方向层**：当前 Walk 片段的归一化相位采样 8 个方向循环，按局部速度方向取相邻两段插值；小角度以 3 rad/s 跟随，方向差超过 15° 的部分按 gain 加速（封顶 6.5 rad/s），WD→WA（-45°→+45°）约 0.25 s 连续扫过 `Fwd_R→Fwd→Fwd_L`。键盘相反键同时按住时以**最后按下**的一侧为准（D 仍按住时按 A 立即变 WA，不再经过 W）；W/S、A/D 反向导致速度过零时连续层保持上一方向、不退化成 Idle/搜索。连续 Walk 时跳过 Walk→Walk 搜索，保留入口片段作为相位/根参考；停步、转向仍走原搜索。`--no-continuous` 回到单片段 MM 做 A/B；`--continuous-probe` 以 15° 步进扫 360°，末尾再做 WD→WA 90° 与 W→S 135° 跳变；`--opposite-probe` 复现键盘对按与快速来回；
- 脚滑门禁不再依赖脚锁相位：脚锁关闭时按数据库 `FootPhase::Support` 采样，并要求至少一个稳定样本；报告同时打印最大/平均种植脚世界速度，门禁用平均值，避免 landing/toe-off 的单帧噪声；
- 搜索 10 Hz、改进阈值 0.82、冷却 21 tick（覆盖 350 ms 过渡）；方向项 `DirectionWeight=10` 防止纯侧移退化到斜向片段；移动中查询带 `MotionQueryFlagLocomotion`，候选限定 Walk，当前不是 Walk 时强制切换；连续 Walk 时方向由 8 段混合覆盖，跳过 Walk→Walk 搜索，停步/转向查询仍照常搜索；
- 站立转向分层：< 45° 只扭 spine/neck/head，骨盆和脚不动；> 45° 播 RM Turn 片段。100°–170° 默认用 Turn90 分段（先 90°，剩余角在同一状态里立即接第二段，不回到 Idle、不吃 cooldown），只有接近 180°（约 ≥172°）才用 Turn180；避免 UAL Turn180 中段约 0.159 m 的膝横向偏移。到目标角或片段末帧立即停并 force switch 回 Idle/Walk。Turn 片段来自 `UAL1_RM`/`UAL2_RM`，pose 剥离 root yaw，运行时用 `RootYawDelta` 驱动角色 yaw；移动中不播 turn-in-place。
- 移动中不播 turn-in-place：相机可自由绕角色旋转，但 WASD/朝向使用 `ControlYaw` 控制帧——移动中以 2.5 rad/s、站立时以 8 rad/s 跟随视角。**速度不再按 2.5 rad/s 旋转**，而是直接向 wish 向量加减速：W→S 先沿原方向减速到 0 再倒退（`Walk_Bwd`），W→A/D 直接侧移（`Walk_L/R`），身体保持朝控制帧、不转圈；动画按相对方向直接切 cardinal Walk。**视角单 tick 变化超过 3 rad/s 时控制帧冻结 0.15 s（检查模式）**：角色保持当前走向、相机绕角色观察；松手后控制帧再以 2.5 rad/s 追上视角。否则相机持续快转时角色只能一直走半径 ~0.48 m 的小圆，看起来像卡住（尤其镜头绕到正面时）。`--camera-steer` 关闭冻结、恢复持续用视角转向。相机甩到角色正面时原始视角与身体的 `bv` 可以到 180°，但控制帧只要求角色做得到的角速度，不会触发 Walk_Bwd/抖动；
- 转向请求保留本次峰值角用于 `Turn90` / `Turn180` 片段分类，但目标角随相机重定向；相机回到身体已转过的位置时取消剩余 `RootYawDelta`，不再追旧目标；±180° 会把半圈目标归一到当前转向方向，避免 `remainder` 符号把正常 180° 误判成反向并取消；只有无 WASD 输入时才允许 turn-in-place；
- 播放 Turn90/180 时角色 Yaw 按片段时长跟随（90° ≈ 0.79 rad/s，180° ≈ 1.88 rad/s），避免身体先转完、动画还在转；
- 角色朝向跟随视角（移动中经控制帧限速），WASD 相对控制帧移动；原始相机可以任意绕角色转到正面做检查，动画方向不会被相机甩动带偏；
- `--no-mm` 时回退到硬切换状态机：Idle、八向 Walk、Turn90_L/R、Turn180_L/R；45°–100° 用 Turn90，≥100° 用 Turn180，只播放目标角对应的片段比例；
- 水平移动使用极简 collide-and-slide（圆 vs AABB、低台阶跳过），垂直方向只做地面吸附；
- 默认使用 `TestScene::BuildFlat` 的中性平地；`--scene full` 打开带台阶、斜坡和障碍盒的 `TestScene::Build()`；
- 支撑面不再写死 `y=0/+Y`：每只脚从场景向下 trace，使用实际命中点、法线和材质摩擦；平地/台阶/斜坡共用同一条查询路径；
- 窗口标题显示当前片段、WASD 掩码、`bv`（身体相对原始视角）、`cv`（控制帧相对原始视角）、`vb`（速度相对身体）、搜索 cost、过渡权重与 `REC` 指示；
- 默认绘制查询轨迹（青色）与选中候选轨迹（橙色）；`--no-trajectory` 关闭；
- 不绘制骨架、支撑面、根路径或脚端锚点。

## 参数

| 参数 | 作用 |
|---|---|
| `--model PATH` | 指定主 glTF/GLB 资产；默认 UAL1.glb，仍会合并默认 UAL2 supplement |
| `--supplement PATH` | 指定 UAL2 补充资产；默认按 `--rm` 选 UAL2.glb / UAL2_RM.glb |
| `--no-supplement` | 不合并补充资产；自定义骨架或只想用单资产时使用 |
| `--headless` | 不创建窗口，用固定步长驱动 `TickLab()`，打印 `ANIM_HEADLESS` / `HEADLESS_OK` |
| `--frames N` | headless 帧数；可视化模式下为自动退出前的渲染帧数 |
| `--hidden` | 创建隐藏窗口，用于离屏截图 |
| `--mm` | 默认；启用 Motion Matching |
| `--no-mm` | 关闭 Motion Matching，回退硬切换状态机 |
| `--no-trajectory` | 关闭查询/候选轨迹调试绘制 |
| `--monkey` | 无窗口猴子测试：模拟 WASD + 相机转向，覆盖 Idle、4 个 cardinal Walk、四种 Turn |
| `--steady` | 无窗口稳定行走 10 s + 停步 3 s，输出 `maxJointStep`、种植脚平均/最大速度、夹紧数并做质量门禁 |
| `--stop-probe` | 停步探针：满速行走后松键，验证 Walk→Idle 及时切换且播放率不低于 0.55×，不出现 0.2× 慢放 |
| `--start-probe` | 起步探针：Idle 按 W，验证 Walk 首次选中 tick、选中前身体位移与起步段种植脚速度 |
| `--transition-probe` | 过渡探针：交替 W/A/D，比较过渡期与稳态的踝/膝速度、关节步长 |
| `--fore-aft-probe` | 前后/左右切换探针：W→S 应直接减速倒退（Walk_Bwd）、W→A 直接侧移（Walk_L），身体不转、路径不扫圆 |
| `--crossfade` | 过渡回退到旧 source/target 双实例 crossfade；与默认 inertialization 做 A/B |
| `--auto-walk` | 可视化模式自动按住 W，用于走路截图/人工检查 |
| `--cost-probe` | 打印纯左移查询下各 Walk 片段的代价与轨迹特征，诊断方向特征 |
| `--diagonal` | 原生 8 向 Walk 搜索（默认开启）；连续混合层始终使用 8 段 |
| `--no-diagonal` | 回退 4 cardinal 搜索做 A/B；连续层仍使用 8 段，但入口主片段只从 cardinal 里选 |
| `--rm` | 使用 UAL1_RM/UAL2_RM；需要 `--mm`。运行时剥离姿势水平根位移，Lab 消费 `RootDelta` 移动角色 |
| `--no-rm-turn` | 诊断选项：跳过 RM Turn 合并，验证非 RM Turn 的控制器补角回退 |
| `--scene flat\|full` | 平地 / 带台阶、斜坡、障碍的完整测试场景；默认 flat |
| `--spin` | 快速点按 WASD + 相机跳转的腿部几何诊断（打印 kneeLateral / legRatio / ankleTwist；超阈值返回失败） |
| `--turn-probe` | 站立转向分层探针：30/45 只扭上半身，60–180 播 RM Turn；同时打印 kneeAccel / reversals / lockChanges / pivotSpeed / pivotKnee，并验证 180° 中途收回到 45° 的重定向；`--no-rm-turn` 可验证非 RM 片段回退 |
| `--turn-move-probe` | 移动转向探针：W 保持移动，tick 90 把相机甩 180°，门禁为朝向跟随 ≤ 2.5 rad/s、身体/速度夹角 < 0.60 rad、不出现非 Forward Walk、且移动中输入不选 Turn 片段 |
| `--reverse-probe` | 反向视角探针：移动中把相机瞬转 180°、每 0.5 s 甩相机或连续绕转，覆盖 W/A/D/W+A/W+D；门禁为除 S（真后退）外不得选中 Walk_Bwd，且 W/A/D 必须选到对应 cardinal Walk |
| `--camera-spin-probe` | 按住 W 以 6 rad/s 连续转视角 0.5 s：检查控制帧冻结后角色走向不漂移，停手后 1.5 s 内转向最终视角，且始终 Walk_Fwd、无 Bwd |
| `--continuous-probe` | 模拟手柄左摇杆以 15° 步进扫 360°，并做 WD→WA 90°、W→S 135° 跳变：检查 8 段 Walk 混合连续扫过、速度方向跟随、关节步长不尖峰 |
| `--opposite-probe` | 键盘对按探针：D 按住时按 A 应直接变 WA；W/S、A/D 快速来回时速度过零但主片段保持 Walk |
| `--native-8-probe` | 关闭连续层，8 个方向分别验证是否选中 8 个原生 Walk 片段 |
| `--no-continuous` | 回到单片段 Motion Matching 做 A/B；默认是 8 向连续混合 |
| `--camera-steer` | 关闭视角快转时的控制帧冻结，恢复持续用视角转向（与非检查模式 A/B） |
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
ANIM_HEADLESS mode=mm frames=10 clip=Walk_Fwd_Loop time=0.018 pos=(0.09,0.00,-0.01) yaw=1.71 distance=0.092 mmReady=1 evaluated=95
HEADLESS_OK
~~~

`--headless` 会按住 W 驱动真实 `TickLab()`；MM 模式下要求数据库 ready、至少搜索过一次、并产生位移；数据库失败时返回非 0。

## 资产边界

- `UAL1.glb`、`UAL2.glb` 保持只读；UAL2 片段只在内存中合并，不写回资产；
- Walk 与 Turn180 来自 UAL2，Turn90 来自 UAL1；默认只用 body-forward 的 cardinal Walk；Turn90/180 的 RM 版本从 `UAL1_RM`/`UAL2_RM` 合并并剥离 root yaw；
- 不再存在 `AIAnimationLibrary` 方向补丁，也不再有 `bake-anim-supplement.cmd` / `extract_ual2_walk.py`；
- 后续需要方向动作时，应直接使用 UAL1/UAL2 现有片段，或另行设计资产流程，不在本 Lab 内生成补丁。

## 测试

~~~cmd
ctest --test-dir Build/out/dev -R CBLAnimationLab --output-on-failure   # 测试名保留历史命名，实际运行 CBLDemo --mode animation
~~~

CTest 的 22 个 Lab 用例都跑真实 `TickLab()`：

- `CBLAnimationLabHeadlessSmoke`：`--headless --frames 10`，验证 UAL1/UAL2 加载、MM 数据库、搜索与实际位移；
- `CBLAnimationLabHeadlessStateMachine`：`--headless --frames 10 --no-mm`，验证硬切换回退也能推进；
- `CBLAnimationLabHeadlessFullScene`：`--headless --frames 60 --scene full`，验证完整场景与支撑面 trace；
- `CBLAnimationLabMonkey`：`--monkey --seed 1 --mm --no-diagonal`，4-cardinal 旧门禁（原生 8 由 native-8/continuous 覆盖）；
- `CBLAnimationLabMonkeyRootMotion`：`--monkey --seed 1 --mm --rm`，RM 根位移消费；
- `CBLAnimationLabMonkeyCustomModel`：`--model <UAL1.glb> --monkey --seed 1 --mm --no-diagonal`，验证 `--model` 仍加载默认 UAL2 supplement；
- `CBLAnimationLabMonkeyStateMachine`：`--monkey --seed 1 --no-mm`；
- `CBLAnimationLabSteady`：`--steady --mm`，固定 W 10 s 后松开 3 s；
- `CBLAnimationLabSteadyRootMotion`：`--steady --mm --rm`；
- `CBLAnimationLabStopProbe`：`--stop-probe`，满速行走后松键，检查 Walk→Idle 的 tick 与 Walk 最低播放率；
- `CBLAnimationLabStartProbe`：`--start-probe`，Idle 按 W，检查 Walk 首次选中 tick、选中前位移、起步种植脚速度；
- `CBLAnimationLabTransitionProbe`：`--transition-probe`，交替 W/A/D，检查过渡期踝速度/关节步长相对稳态是否异常放大；
- `CBLAnimationLabTurnProbe` / `CBLAnimationLabMovingTurnProbe` / `CBLAnimationLabReverseProbe` / `CBLAnimationLabSpin`：站立分层、移动转向、反向视角与腿部几何诊断；Spin 使用 `--spin --no-diagonal` 的 4-cardinal 基线；
- `CBLAnimationLabCameraSpinProbe`：`--camera-spin-probe`，W + 连续 6 rad/s 转视角 0.5 s，检查控制帧冻结（走向不漂移）与停手后的转向；
- `CBLAnimationLabForeAftProbe`：`--fore-aft-probe`，W→S / W→A，检查直接切 Bwd/L、身体不转、路径不扫圆；
- `CBLAnimationLabContinuousProbe`：`--continuous-probe`，模拟左摇杆 24 个角度，检查 8 段 Walk 混合覆盖、方向跟随与关节步长；
- `CBLAnimationLabOppositeProbe`：`--opposite-probe`，D 按住时按 A 必须变 WA；W/S、A/D 快速来回保持 Walk、无 clip 切换；
- `CBLAnimationLabNative8Probe`：`--native-8-probe`，关闭连续层，检查 8 个方向是否分别选中 8 个原生 Walk；
- `CBLAnimationLabRecordReplay`：`--record-selftest`，脚本输入落盘后重新解析并逐 tick 重放；

门禁：

- `maxJointStep < 0.12 m`；
- 种植脚必须至少有一个稳定 Support 样本，平均世界速度 < 0.6 m/s（steady）/ < 1.0 m/s（monkey）；
- 夹紧 < 400 tick；
- 移动中输入时不得选 Turn 片段（`turnMoving=0`）；移动转向探针要求朝向跟随 ≤ 2.5 rad/s、身体/速度夹角 < 0.60 rad，且不出现非 Forward Walk；
- 反向视角探针：相机甩到角色正面时，W/A/D/W+A/W+D 的每一帧都不得选中 `Walk_Bwd*`；只有 S 允许（且必须）选中 `Walk_Bwd_Loop`；W/A/D 瞬转场景必须分别出现 `Walk_Fwd/L/R_Loop`；每个场景至少一半 tick 必须是 Walk（防止卡在 Idle 滑行）；
- 相机甩动探针：6 rad/s 转 0.5 s 时 body 漂移 < 0.30 rad、角色前进 > 0.40 m；停手后 1.5 s 内 body 与最终视角差 < 0.35 rad；两段都必须是 `Walk_Fwd_Loop`，不得出现 `Bwd`；
- 连续方向探针：24 个角度（15° 步进）+ WD→WA 90° + W→S 135°，最大方向误差 < 0.17 rad、Walk 帧占比 > 95%、连续混合激活占比 > 90%、关节步长 < 0.12 m；当前实测误差 0.000、占比 1.000、步长 0.098 m；
- 原生 8 向探针：8 个 45° 方向的实际片段必须逐一等于 `Walk_Fwd/Fwd_L/L/Bwd_L/Bwd/Bwd_R/R/Fwd_R_Loop`，当前 8/8；
- 键盘对按探针：D 按住时按 A 的局部方向必须直接到 +45°（误差 < 0.20 rad）；W/S、A/D 快速来回时 Walk 占比 > 95%、连续混合占比 > 90%、clip 切换 ≤ 1、关节步长 < 0.12 m；当前 45.0°、1.000/1.000、0 次、0.107 m；
- 录制/回放：`REPLAY_OK`（片段逐 tick 一致、末位置误差 < 1 mm）；日志必须能重现录制时的片段序列，否则说明录制漏了状态；
- 停步：松键后 `idleTick ≤ 12`（0.2 s 内切 Idle）、Walk 最低播放率 `≥ 0.55`、停步段不得出现 `Walk_Bwd`；
- 起步：松手按 W 后 `walkTick ≤ 2`、Walk 选中前身体位移 < 0.05 m、起步种植脚速度 < 1.2 m/s、关节步长 < 0.10 m；
- 过渡：过渡期踝速度 ≤ 稳态 **1.20×**、过渡关节步长 < 0.06 m；当前 350 ms inertialization + 直接 cardinal 切换实测 1.12× / 0.041 m，300 ms 时 1.25×，200 ms 时 1.86×、旧 crossfade 2.01×；
- 前后/左右：W→S 段 body 漂移 < 0.20 rad、横向漂移 < 0.30 m、沿原方向后退 > 0.50 m、末速度向后、clip 含 `Bwd`；W→A 段 body 漂移 < 0.20 rad、左移 > 0.40 m、末速度向左、clip 为 `Walk_L`；
- `--pivot-lock` 是实验项，默认关闭；固定单脚在大角度仍可能把膝/踝拉向外，因此不进入 CTest 门禁；
- `--turn-probe` 增加最终显示姿态膝横向门禁：≤170° 时 < 0.14 m，180° 时 < 0.18 m；`displayKnee` 同时打印。
- MM 模式下 `MotionMatchingReady` 为真、确实搜索过帧，并统计 `mmClips` / `mmTrans`（片段切换数与过渡生效 tick 数）。

猴子测试要求实际观察到 Idle_Loop、4 个 cardinal Walk（Fwd / L / Bwd / R）、Turn90_L/R、Turn180_L/R 和位移；对角变体默认排除（身体朝向约定不同，见下）。

跑多个 seed：

~~~cmd
pwsh -File Test/Animation/Monkey/monkey-anim-lab.ps1 -Seeds 10 -Mode both
~~~

Full regression:

~~~cmd
ctest --test-dir Build/out/dev --output-on-failure
~~~

## 已知边界

- Motion Matching 是经典数据库版，没有 LMM / 神经搜索；
- 默认场景仍是平地；`--scene full` 只是提供台阶/斜坡/障碍，不做场景脚本或 Kernel 接触求解；
- 脚锁、地面重基、根账本、长时程搜索仍默认关闭；代码与单测存在，但 Lab 还没有把它们接成验收路径；
- 移动转向是“2.5 rad/s 限速速度转向 + 2.5 rad/s 身体朝向”，不是真正的 moving-turn/pivot 片段；移动转向不锁支撑脚；
- 站立 Turn 的 pivot 锁只作用于最终渲染姿态，不写 MotionReport/搜索状态；支撑脚在 Turn 开始时选定，中途换脚不会重新选；默认关闭，`--no-mm` 仍走 Player 硬切，不参与 pivot；
- `--rm` 只消费水平 root 位移；root yaw 已由 RM Turn 链路处理，非 Turn RM 片段的 root yaw 仍不消费；
- UAL1/UAL2 没有 Walk_Start / Walk_Stop 片段；起步靠 MM + 惯性化，停步在 0.75 m/s 强制 Idle 搜索抵消距离匹配的 0.2× 慢放，仍不是 authored stop；
- 移动没有冲刺、跳跃、重力、斜坡限制或完整角色胶囊；
- 没有 HUD 或调试叠加；
- 动画质量仍需人眼判断；数值门禁只能抓跳变/脚滑，不替代观感。

## 2026-10 连续性修复

- 非循环片段末帧不再被 `SetTime` 的 fmod 折回第 0 帧；`Sprint_Exit`/Turn 的末帧跳变已消失。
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
- `--rm` 在运行时逐帧剥离 Extract 片段的水平 root 位移，Lab 消费 `RootDelta` 驱动位置；Walking 循环不再回跳，`--rm` 只允许与 `--mm` 同用。
- 脚滑门禁改为按数据库 Support 相采样、跳过 crossfade/换片段/转向/teleport，要求样本 > 0，并用平均世界速度而非单帧最大值；landing/toe-off 的单帧噪声不再误报。
- `--model` 默认仍加载 UAL2 supplement，新增 `--supplement` / `--no-supplement`；只有补充资产缺失时才回退到 `Walk_Loop`。
- `--headless` 改为驱动真实 `TickLab()`，断言 MM ready/搜索/位移；新增 state machine、RM、custom model、full scene 的 CTest。
- 支撑面改为逐脚向下 trace，使用实际命中点/法线/材质摩擦；新增 `--scene full`。
- 移动转向：朝向和速度方向都按 2.5 rad/s 限速；相机 180° 反转时速度不会瞬间反向，避免选中 Walk_Bwd；新增 `--turn-move-probe` 身体/速度夹角门禁。
- 上一条只限速了实际运动，查询轨迹仍用相机相对的 `DesiredVelocity`（输入意图）直接外推：移动中把视角甩到角色正面时，意图瞬间反向而身体/速度还在原方向，轨迹整条朝后，搜索会切到 `Walk_Bwd` 并随 10 Hz 搜索反复换片段，表现为向后摔倒般的倾斜抖动。查询改为从当前速度出发、按同一组转向/加减速限速预测 0.2/0.4/0.6 s 的可达轨迹（静止起步按 wish 加速、松输入沿速度滑行减速）；新增 `--reverse-probe` 覆盖 W/A/D/W+A/W+D 的瞬转、连续甩相机与绕转，门禁除 S 外不得选 `Walk_Bwd`。
- 相机可以比角色转得快一个数量级（录制实测 1000°/s 以上），仅限速查询还不够：视角仍会瞬间领先身体 180°，键位点按会拉开速度/身体夹角，片段照样在 `Walk_Fwd/L/Bwd` 之间跳。新增 `LabMoveState::ControlYaw` 控制帧（移动 2.5 / 站立 8 rad/s 跟随视角），WASD、身体朝向、查询方向特征统一用控制帧；原始相机只负责观察，可自由绕到正面。同一份 47 s 录制（W 按住 + 快速甩相机 + W/D 点按）从 295 帧 `Walk_Bwd`、`maxWishBody=177.5°`、11 次换片段降为 **0 帧 `Walk_Bwd`、`maxWishBody=90°`**，只剩 `Walk_Fwd` 与松开按键时的 1 帧 `Turn90`。
- 控制帧把对角输入稳定在 45°，反而暴露了 4 cardinal 数据库的 Idle 陷阱：Idle 零位移特征比最近的 Walk 便宜，`W+D` 会卡在 Idle 滑行。移动查询新增 `MotionQueryFlagLocomotion`（候选限定 Walk；当前不是 Walk 强制切换，已是 Walk 走改进阈值），方向门限 45°→30°；`--reverse-probe` 新增 W+A/W+D 的 20 rad/s 甩动场景与“至少一半 tick 在走”门禁，全部通过。
- 停步慢放：松键后没有输入，但 locomotion flag 仍把速度 ≥0.2 m/s 的片段限定为 Walk；Walk 的播放率 = bodySpeed / 1.1，Clamp 下限 0.2×，于是速度掉到 0 前会以 0.2× 爬行到下一次 Idle 搜索（实测 8–18 tick），看起来就是慢放。现在速度 <0.75 m/s 时撤销 locomotion 限制、取消当前过渡并立即请求 Idle-only 搜索：Walk 最低 ≈0.68×，Idle 在 3–6 tick 内接上；新增 `--stop-probe` 门禁（idleTick ≤ 12、minScale ≥ 0.55、停步段无 Walk_Bwd）。
- 站立 Turn：峰值角只用于 Turn90/180 分类，目标角随相机重定向；相机回到已转过的位置时取消剩余 RootYawDelta；新请求/取消立即 RequestSearch，不再等 0.25 s 搜索窗口；上半身退出速率降到 4 rad/s，避免进入 Turn 时头胸快速回正。
- 过渡观感：旧 crossfade 同时推进 source/target，target 速度被权重从 0 拉到 1；200 ms 时方向切换的偏移还要在 0.2 s 内把脚从旧相位拉到新相位，实测过渡踝速度是稳态 1.86–2.01×，就是“衔接处忽然变快”。Lab 默认改为 **inertialization**：target 全速播放，切换瞬间的显示姿态差作为偏移按 smoothstep 衰减，且用上一 tick 的 `FinalPose` 做 old pose，连续切换不跳变。350 ms 后 W/A/D 方向切换的踝速度 1.12×、过渡步长 0.041 m；Turn 片段保持 200 ms，避免慢速 120° 转身在片段结束前没送到目标角。新增 `--transition-probe` 门禁（过渡踝速度 ≤ 稳态 1.20×、步长 < 0.06 m）与 `--crossfade` A/B 开关。
- 步行前后/左右：旧 `StepMovement` 把速度方向按 2.5 rad/s 旋转，满速 W→S 会沿半径 0.48 m 扫半圆、W→A 扫四分之一圆，看起来就是“前后左右都要转圈”。现在速度直接向 wish 向量加减速：W→S 先沿原方向减速到 0 再倒退，W→A/D 直接侧移；身体仍朝控制帧，不跟着速度方向转身，动画按相对方向进入 8 段 Walk 混合。`--fore-aft-probe` 实测 W→S：body 漂移 0.000 rad、横向 0.00 m、后退 1.94 m、`Walk_Bwd_Loop`；W→A：body 漂移 0.000 rad、左移 1.64 m、`Walk_L_Loop`。
- 原生 8 向 + 连续无极 Walk：之前搜索只启用 4 个 cardinal，斜向输入只能落到最近的 cardinal，45° 之外没有真正的方向动画；现在默认启用 UAL2 的 8 个原生方向 Walk，`--native-8-probe` 实测 8/8 方向分别命中 `Walk_Fwd/Fwd_L/L/Bwd_L/Bwd/Bwd_R/R/Fwd_R`。运行时增加 `LocomotionBlendConfig`，在这 8 个原生循环上按局部速度方向取相邻两段插值；当前 Walk 片段只提供归一化相位，8 段共用相位；方向段用 smoothstep，小角度以 3 rad/s 跟随，>15° 部分按 2.5 gain 加速、封顶 6.5 rad/s，WD→WA 直接连续扫过 `Fwd_R→Fwd→Fwd_L`，不再做整体 pose crossfade。键盘 A/D、W/S 对按时以最后按下的一侧为准（D 按住时按 A 立即变 WA），并在速度过零时保留上一混合方向，不再退化成 Idle/搜索；`--opposite-probe` 实测 pairDir 45.0°、Walk/混合 1.000、clip 切换 0、关节步长 0.107 m。连续 Walk 时跳过 Walk→Walk 搜索，停步/转向仍照常；`--no-continuous` 可回到纯原生 8 向硬切，`--no-diagonal` 回退 4 cardinal。左摇杆直接映射连续方向/模拟速度；键盘仍覆盖 8 个 45° 方向，任意角度由混合层补齐。`--continuous-probe`（15° 步进 24 个角度 + WD→WA 90° + W→S 135°）实测方向误差 0.000、Walk/混合占比 1.000/1.000、关节步长 0.098 m；`--replay` 的录制头新增 `continuous=0/1`。
- 起步平移：Idle 阶段 10 Hz 搜索可能正处在一次 Idle→Idle 帧切换过渡里（BlendActive=true），按 W 后搜索被挡约 0.1–0.3 s，身体先加速、动画还停在 Idle，实测走 0.13 m 才切 Walk。现在按 W 的沿上 `CancelTransition()` + 立即搜索，起步 Idle→Walk 过渡改为 180 ms；实测 Walk 在 tick 0 选中、选中前位移 0.002 m（原 0.13 m），起步种植脚速度约 0.99 m/s。新增 `--start-probe` 门禁（walkTick ≤ 2、preWalk < 0.05 m、种植脚 < 1.2 m/s、关节步长 < 0.10 m）。
- 相机甩动“卡住”：控制帧只按 2.5 rad/s 追视角，按住 W 持续快转相机时角色会一直走半径 ≈0.48 m 的小圆，镜头绕到正面看就像卡住/倒着走。现在视角单 tick 变化 > 3 rad/s 时冻结控制帧 0.15 s，角色保持当前走向、相机只负责观察；停手 0.15 s 后控制帧再以 2.5 rad/s 追上视角。`--camera-spin-probe`（6 rad/s 转 0.5 s）实测 body 漂移 0.000 rad、停手 1.5 s 后与最终视角差 0.000 rad、前进 1.16 m、始终 `Walk_Fwd_Loop`；`--camera-steer` 可关闭冻结做 A/B。
- 日志自动化：可视化启动即逐 tick 写 CSV（每 60 tick flush），同目录 `.summary.txt` 每 2 s 自动刷新、退出写 final；启动/退出打印绝对路径，F9 只是可选 flush+复制。`--hidden` 的截图/自动测试不落文件。
- pivot 软支撑锁保留为 `--pivot-lock` 实验项；当前原型换脚/重锚仍有脚速和关节步长尖峰，不能作为默认。默认关闭，腿部完全走 authored Turn/Idle。
- 100°–170° 改用 Turn90 分段并立即接手第二段，避免 Turn180 中段宽膝姿态和分段之间的停步；Turn 结束请求 `MotionQueryFlagIdle`，收尾搜索只允许 Idle，避免选到 Walk_Bwd。`--turn-probe` 新增显示姿态膝横向门禁（≤170°: 0.14 m；180°: 0.18 m）。
- FootPhase 标注增加 2 帧迟滞；crossfade 期间脚锁/重基改用 source/target 混合后的有效脚相位，并在任一侧为 Turn 片段时跳过脚锁。
- 启动时窗口切相对鼠标模式可能补发 warp motion，造成相机/角色瞬间 Turn90；进入相对模式/重新获得焦点后 150 ms 内忽略鼠标 motion。
- 修复 180° 转身在 `turnProgress` 约 20° 时被误取消、随后控制器以 8 rad/s 无动画补转的问题：`targetDelta` 接近 ±180° 时按 `turnProgress` 符号归一，不再触发 `opposite` 取消。
- `--no-mm` 阈值改为 45°–100° Turn90、≥100° Turn180，并按目标角只播放片段比例，120°/140° 不再走 10 rad/s 无动画平滑转向。
