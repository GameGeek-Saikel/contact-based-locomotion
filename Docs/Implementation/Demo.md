# Demo

`CBLDemo` 是 SDL3 + OpenGL 3.3 的 3D 测试场景。当前动画实现：片段采样、批处理、根偏移、局部 IK。Stage B 接入 Motion Matching、脚锁、地面重基。

> 方向动画说明：UAL1 只有前向 in-place 片段。方向补丁资产 `Demo/Assets/AIAnimationLibrary` 已移除，Demo 不再探测或加载补充资产；缺失的 Walk 方向由 `MotionAdapter` 在内存中生成运行时占位，Turn 仍由运行时程序化生成。这些占位只用于验证 8 向搜索、RequiredTags 转身和过渡，不是动捕质量。

`Scripts\run-demo.cmd` 默认构建 dev 预设并启动 `--mm --camera-relative` Demo；传入 `--no-mm` 时脚本不再附加 `--camera-relative`，以保持 legacy 路径可回归。设置 `CBL_RUN_DEMO_WAIT=1` 可同步运行并传播 Demo 退出码（本地验收/CI 用），默认仍是 detached `start`。

## 运行

~~~cmd
Scripts\run-demo.cmd
Build\out\dev\Demo\CBLDemo.exe --anim Sprint_Loop --cam-distance 4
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
| `mm` / `motion` | 青色查询轨迹（0.2/0.4/0.6 s）与琥珀色选中候选未来轨迹 |

## 场景

| 地形 | 用途 |
|---|---|
| 四材质带 | 牵引混合、材质响应 |
| 六级台阶 | 上台阶、逐脚探针 |
| 斜坡 | 坡度、重力切向、接地重基 |
| 矮墙/柱 | 跨步、避障 |
| 高台 | 落地吸收 |
| 窄梁 | 平衡约束 |

## 示例

~~~bash
Build\out\dev\Demo\CBLDemo.exe --frames 50 --hidden --no-vsync --cam-distance 3.4 --screenshot shot.png
Build\out\dev\Demo\CBLDemo.exe --hidden --fixed-dt 0.0166667 --spawn 10,0 --ground structure --trace-contacts --frames 600
~~~

## 当前实现

- `--mm` 时 Demo 从 UAL1 采样骨架/片段构建 `Anim::MotionDatabase`，由 `MotionRuntime` 做 30 Hz 搜索与 60 Hz 姿态求值，最终 local pose 经 `AnimationPlayer::ApplyLocalTransforms` 写回。
- `--no-mm` 保留 legacy 步态切换与 `ApplyPoseReturn`；两条路径共用探针、内核与渲染。
- 默认 `--camera-relative`：移动基底取角色/相机前向，W 沿角色面朝方向，A/D/S 为相对该方向的侧移/后退；`--world-relative` 可回退地图绝对轴。Camera-relative 只在 MM 开启时生效，`--no-mm` 自动回到 legacy 世界基底。
- 根骨偏移 / 脚锁在 MM 路径由 `GroundRebase` / `FootLockSolver` 承担；legacy 路径保留原反馈逻辑。
- 姿态求值位于物理步内；当前 Demo 保留动画先于 kernel Step 的顺序（见 FramePipeline 的“当前 Demo 顺序”）。
- 场景碰撞使用地面区域与 AABB；复杂地形与多角色性能以 Bench 与 Testing 为准。
- 内容限制与调参项见 [AnimationRuntime.md](AnimationRuntime.md)。
