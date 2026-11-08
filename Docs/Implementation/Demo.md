# Demo

`CBLDemo` 是 SDL3 + OpenGL 3.3 的 3D 测试场景。当前动画实现：片段采样、批处理、根偏移、局部 IK。Stage B 接入 Motion Matching、脚锁、地面重基。

> 方向动画说明：UAL1 只有前向 in-place 片段。方向补丁资产 `Demo/Assets/AIAnimationLibrary` 已移除，Demo 不再探测或加载补充资产；缺失的 Walk 方向由 `MotionAdapter` 在内存中生成运行时占位，Turn 仍由运行时程序化生成。这些占位只用于验证 8 向搜索、RequiredTags 转身和过渡，不是动捕质量。

`CBLDemo` 是**唯一**的 Demo 可执行文件。三种模式由启动参数 `--mode` 选择，脚本按模式决定是否注入默认参数：

| 模式 | 启动 | 内容 |
|---|---|---|
| `integrated`（默认） | `Build\cbl.bat -Task run` | 内核角色 + Motion Matching + 协同桥；附加 `--mm --camera-relative` |
| `animation` | `Build\cbl.bat -Task run -Mode animation` | 纯动画：UAL 角色、MM、Shift+移动 奔跑（优先 Run_*/Jog，Sprint 仅回退；含起止与 RM 兼容）、显示层脚部穿透/坡面修正、探针、录制回放、默认测试地形；不驱动内核角色 |
| `physics` | `Build\cbl.bat -Task run -Mode physics` | 纯物理：胶囊代理、接触求解；追加 `--headless` 走固定脚本 CLI |

增量构建后跑 7 项无窗口探针并渲染一张截图，失败时返回非零码。

传 `--no-mm` 时 `integrated` 模式不再附加 `--camera-relative`，以保持 legacy 路径可回归。设置 `CBL_RUN_DEMO_WAIT=1` 可同步运行并传播退出码（本地验收/CI 用），默认仍是 detached `start`。

## 运行

~~~cmd
Build\cbl.bat -Task run
Build\cbl.bat -Task run -Mode animation --headless --frames 10
Build\cbl.bat -Task run -Mode physics --headless --frames 600
Build\out\dev\Demo\CBLDemo.exe --anim Jog_Fwd_Loop --cam-distance 4
~~~

## 控制

| 输入 | 轨道模式 | 自由模式 |
|---|---|---|
| 左/右键拖动 | 环绕目标 | 自由看 |
| 中键拖动 | 平移目标 | — |
| 滚轮 | 缩放 | 调速 |
| `W/A/S/D` | 驱动角色 | 前后左右平移 |
| `Q/E` | — | 下降/上升 |
| `Shift` | — | 加速 |
| `F` | 跟随轨道 -> 固定轨道 -> 自由 | 自由 -> 跟随轨道 -> 固定轨道 |

三个状态构成一个循环；长按 F 的键盘自动重复已被过滤，不会在一帧内跳过多档
（旧实现在“固定轨道”分支里把跟随重新打开，自由模式因此永远进不去）。
| `Esc` | 退出 | 退出 |

## 参数

| 参数 | 含义 |
|---|---|
| `--width` / `--height` | 窗口尺寸，默认 1280×720 |
| `--frames <n>` | 渲染 n 帧后退出 |
| `--hidden` | 隐藏窗口 |
| `--no-vsync` | 关闭垂直同步 |
| `--screenshot <path>` | 退出前写 PNG |
| `--gl <major>.<minor>` | 请求 GL 版本；默认 3.3；`auto` 从 4.6 回退 |
| `--model <path>` | glTF/GLB 路径 |
| `--anim <name>` | 初始动画；默认 `Idle_Loop`；`none` 绑定姿势 |
| `--anim-speed <x>` | 播放倍速 |
| `--list-anims` | 列出动画 |
| `--measure-gait` | 测量步态 authoring 速度 |
| `--cam-distance` / `--cam-yaw` / `--cam-pitch` | 轨道相机 |
| `--cam-target-height <m>` | 注视点相对脚底高度 |
| `--camera-mode <orbit\|fly>` | 初始相机模式 |
| `--debug <list>` | 调试图层 |

轨道跟随的注视点高度按 0.10 s 半衰期 + 4 m/s 限速平滑；角色上台阶、跨台阶或从高台落下时，
镜头不会跟着根高度单帧上跳/下落。水平方向仍即时跟随。实现为 `Demo/Kit/Scene/Camera.h` 的
`SmoothFollowTarget`，Animation Lab 与集成模式共用。
| `--no-debug` | 关闭调试可视化 |
| `--debug-depth-test` | 调试图元参与深度测试 |
| `--input <keys>` | 脚本输入：`W,S,A,D,Q,E,Shift,none` |
| `--input-seconds <s>` | 脚本输入按住时长 |
| `--auto-walk` | `--input W` 简写 |
| `--ground <material>` | 统一地面材质：`asphalt,wetgrass,sand,ice,structure` |
| `--spawn <x>,<z>` | 初始水平位置 |
| `--anim-switch` / `--no-anim-switch` | 按速度切换 Idle/Walk（legacy 路径） |
| `--mm` / `--no-mm` | 启用 / 关闭动画运行时 Motion Matching（默认开启；`--no-mm` 回到 legacy） |
| `--camera-relative` | WASD 相对角色/相机前向（默认），角色面向该方向；A/D/S 自然侧移/后退 |
| `--world-relative` | WASD 回到地图绝对轴（旧行为） |
| `--strafe` | 锁定朝向（世界 +Z），用 A/D/S 演示侧移/后退/转身；Back/Strafe 优先来自独立补充资产 |
| `--trace-mm` | 逐物理步打印 MM 片段/帧/代价/当前代价/评估数/脚锁/根偏移/过渡权重/重基 flags/脚锁夹紧/质量标记 |
| `--fixed-dt <s>` | 固定每帧步长 |
| `--snap-to-ground` / `--no-snap-to-ground` | snap-to-ground 开关 |
| `--step-max <m>` / `--step-over <m>` | 单帧抬升上限 / 前进限高 |
| `--trace-height` / `--trace-velocity` / `--trace-contacts` / `--trace-foot-slip` / `--trace-coupling` | 诊断打印 |

## 调试图层

| 名称 | 内容 |
|---|---|
| `skeleton` / `joints` / `axes` | 骨骼线、关节十字、关键节点轴 |
| `rays` / `probes` | 逐脚地面射线与命中点 |
| `collision` | 碰撞代理：青色查询半径、橙色物理盒 |
| `support` | 支撑法线与内核接触点 |
| `state` | 规范状态位置与轴 |
| `trails` | 脚部轨迹 |
| `mm` / `motion` | 青色查询轨迹（0.2–1.2 s 六段）与琥珀色选中候选未来轨迹 |

## 场景

| 地形 | 用途 |
|---|---|
| 四材质带 | 牵引混合、材质响应 |
| 六级台阶 | 上台阶、逐脚探针 |
| 斜坡 | 坡度、重力切向、接地重基 |
| 矮墙/柱 | 跨步、避障 |
| 高台 | 落地吸收 |
| 窄梁 | 平衡约束 |

动画模式另有自己的地形测试场（`--scene course`：墙、低障碍、楼梯、坡、高台、窄梁），
与上面的集成场景相互独立，见 [Testing/AnimationLab.md](../Testing/AnimationLab.md)。

## 示例

~~~bash
Build\out\dev\Demo\CBLDemo.exe --frames 50 --hidden --no-vsync --cam-distance 3.4 --screenshot shot.png
Build\out\dev\Demo\CBLDemo.exe --hidden --fixed-dt 0.0166667 --spawn 10,0 --ground structure --trace-contacts --frames 600
~~~

## 构建布局

三种模式（同一个 `CBLDemo` 可执行文件）共用一份宿主支撑库 `CBLDemoKit`（窗口、OpenGL 封装、渲染器、场景、调试绘制），
定义在 `Demo/CMakeLists.txt`。它**不链接**内核/动画/协同层；对应的构建期断言现在由 `Demo/Kit`
（`CBLDemoKit`）与 `CBL::PhysicsLabCore` 承担。新增渲染/场景源文件只改这一处，每个源文件只编译一次。

| 目标 | 链接 | 内容 |
|---|---|---|
| `CBLDemoKit` | SDL3 / glad / ImGui / glm | 窗口、截图、DebugDraw、Render/*、Scene/* |
| `CBLDemo` | Kit + Host + Animation + MotionCoupling + PhysicsLabCore | 三种模式：`--mode integrated\|animation\|physics` |

## 当前实现

- `--mm` 时 Demo 从 UAL1 采样骨架/片段构建 `Anim::MotionDatabase`，由 `MotionRuntime` 做 30 Hz 搜索与 60 Hz 姿态求值，最终 local pose 经 `AnimationPlayer::ApplyLocalTransforms` 写回。
- 查询轨迹 6 段 0.2–1.2 s；动画 Lab 用 `Animation/Trajectory.*` 做障碍截断/贴墙预测，集成模式仍是线性预测（只跟随数据库采样时刻）。
- 动画 Lab 的 Shift+移动 是**奔跑**，不再默认使用 Sprint：优先 `Run_Start`/`Run_Loop`/`Run_Stop`（兼容 `Run_Enter`/`Run_Exit`/`Run_End`），没有 Run 资产时用 UAL 的 `Jog_Fwd_Loop`。Run/Jog 的起止片段存在就播放；UAL 没有 Jog 起止，因此只有循环 + 加速斜坡。Sprint 资产独立保留，`--sprint-shield` 才强制回到 UAL2 `Sprint_Shield_Loop` 做 A/B。宿主给查询填 `RequiredClipTags` / `ExcludedClipTags` / `MaxCandidateFrameOffset`，`MotionQueryFlagLockSelection` 跳过单片段阶段的重复搜索；身体跟实际速度方向。松 Shift 但仍移动直接回 Walk；全停时才播放 Run Stop。`--rm` 下奔跑改走输入积分（RM 根速度与步幅不符），Walk/Turn 继续消费根位移。
- `--no-mm` 保留 legacy 步态切换与 `ApplyPoseReturn`；两条路径共用探针、内核与渲染。
- 默认 `--camera-relative`：移动基底取角色/相机前向，W 沿角色面朝方向，A/D/S 为相对该方向的侧移/后退；`--world-relative` 可回退地图绝对轴。Camera-relative 只在 MM 开启时生效，`--no-mm` 自动回到 legacy 世界基底。
- 根骨偏移 / 脚锁在 MM 路径由 `GroundRebase` / `FootLockSolver` 承担；legacy 路径保留原反馈逻辑。
- 姿态求值位于物理步内；当前 Demo 保留动画先于 kernel Step 的顺序（见 FramePipeline 的“当前 Demo 顺序”）。
- 场景碰撞使用地面区域与 AABB；复杂地形与多角色性能以 Bench 与 Testing 为准。
- glTF 动画只接受 `LINEAR` 插值的采样器：加载器会跳过 `STEP` / `CUBICSPLINE` 通道并在 stderr 报一次。
  播放端一律按平移/缩放 lerp、旋转 slerp 取值，把阶跃通道按线性播会把“定格”变成“滑顺过渡”，
  而且是静默的。要支持这两种插值，需要在 `AnimationChannel` 里带上插值模式并在采样处分支。
- 内容限制与调参项见 [AnimationRuntime.md](AnimationRuntime.md)。
