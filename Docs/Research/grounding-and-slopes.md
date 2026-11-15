# 斜坡接地

外部证据与实现参考。

## 症状

胶囊底部为球面。角色水平进入坡面时，碰撞求解沿接触法线推开代理，产生竖直分量。下一 tick 重力把代理拉回坡面，形成高度脉冲。脚盒参与阻挡时，脚盒与胶囊交替推高身体。

## 工业原语

### Rapier snap-to-ground

条件：

1. 移动开始接触地面。
2. 移动包含向下分量。
3. 移动结束离地距离小于 snap 参数。

满足时，角色在移动末尾传送到地面。用途：下楼梯、下坡贴地。

来源：<https://rapier.rs/docs/user_guides/rust/character_controller_snap_to_ground>

### Jolt CharacterVirtual

`ExtendedUpdateSettings` 默认值：

| 字段 | 默认值 |
|---|---|
| `mStickToFloorStepDown` | (0, -0.5, 0) |
| `mWalkStairsStepUp` | (0, 0.4, 0) |
| `mWalkStairsMinStepForward` | 0.02 |
| `mWalkStairsStepForwardTest` | 0.15 |
| `mWalkStairsCosAngleForwardContact` | cos(75°) |

来源：<https://jrouwe.github.io/JoltPhysicsDocs/5.5.0/struct_character_virtual_1_1_extended_update_settings.html>

### Unity Character Controller

参数：

| 参数 | 作用 |
|---|---|
| `PreventGroundingWhenMovingTowardsNoGrounding` | 走向边缘时关闭吸附 |
| `HasMaxDownwardSlopeChangeAngle` | 下坡角度突变时关闭吸附 |
| `MaxDownwardSlopeChangeAngle` | 下坡吸附角度上限 |
| `GetSlopeAngleTowardsDirection` | 按上/下坡缩放速度 |

来源：<https://docs.unity3d.com/Packages/com.unity.charactercontroller@1.3/manual/slope-management.html>

### Unreal Walkable Slope

`Walkable Floor Angle` 默认约 45°。物理体可用 Walkable Slope Override 增大或减小可行走角。

来源：<https://dev.epicgames.com/documentation/en-us/unreal-engine/walkable-slope-in-unreal-engine>

## 先埋后抬

姿态空间解法：

| 符号 | 含义 |
|---|---|
| `q_i, n_i` | 支撑平面点与单位法线 |
| `f_i` | 脚参考点 |
| `u` | 世界 up |
| `d_i` | `n_i · (f_i - q_i)` |
| `c_i` | `n_i · u` |

### 嵌入

~~~
h_embed = -min_i(d_i / max(c_i, eps)) - epsilon
h_embed = clamp(h_embed, -maxEmbed, 0)
~~~

### 抬升

~~~
l_i = max(0, -(d_i + h_embed * c_i))
l_i = min(l_i, maxLift)
p_i = f_i + h_embed * u + l_i * n_i
~~~

两骨 IK 将脚送到 `p_i`。重算 `d_i'`；穿透时补抬，最多 2 次；悬空超限时释放该脚。

### 高度分层

| 空间 | 写者 | 内容 |
|---|---|---|
| 身体空间 | Kernel | 代理高度、碰撞、接触 |
| 姿态空间 | Animation | 根偏移、脚锁、IK |
| 协同空间 | Coupling | 高度请求、根运动残差 |

### 边界

| 场景 | 处理 |
|---|---|
| 平地 | `h_embed ≈ -epsilon`；`l_i ≈ epsilon` |
| 上坡 | `c_i < 1`；按法线换算竖直偏移；脚掌旋转 |
| 下坡 | 逐脚支撑面；腿长超限的脚释放 |
| 两级台阶 | 逐脚平面；先埋到最低面；低脚少抬、高脚多抬 |
| 台阶边缘 | 使用脚实际接触的平面 |
| 陡坡 | 支撑分类过滤；摩擦锥决定滑落 |
| 移动平台 | 锚点与平面按平台速度更新 |
| 跳跃/落地 | 空中关闭重基；落地首帧 `h_embed = 0` |
| 低 ceiling / 墙 | 根偏移后执行包含扫掠 |

## 台阶补充

Foot Placement 以胶囊平面为基准。台阶场景使用：

1. 台阶下方放置简化碰撞平面。
2. 台阶网格使用复杂 trace 通道。
3. 每只脚从趾/跟分别向下 trace。
4. 台阶边缘使用脚掌前后点分别判定。

来源：<https://forums.unrealengine.com/t/footplacement-doesnt-work-well-on-stairs/2675526>

## 本项目实现（2026-11）

Animation Lab 没有台阶专用片段，只在显示姿态上按“先埋后抬”做显示层接地：

| 项 | 实现 |
|---|---|
| 支撑探针 | 每脚 3 点（球/跟/脚底中点）；起点在脚底上方 0.24 m（一级台阶），向下 0.60 m；**不会**命中脚上方的更高踏面 |
| 静止位移 | 三点里取**最大**：刚体踩在能踩到的最高支撑面上；趾尖悬出下一级时由脚跟那一面支撑 |
| 接触状态 | 几何判据 + 迟滞（窗口 −0.04…+0.05 m；离地需 >0.25 m、>0.08 s 且模型空间不上升）；不读运行时足相位 |
| 支撑平面 | 接触期间冻结；锚在**探针命中的支撑点**上，不取脚参考点（俯仰时参考点高 7–8 cm，锚错会浮空）；滑过踏步边缘时支撑高度不跟着掉 |
| 显示根 | 取接触脚（含静止跨级）里**最低**的那只下沉，限幅 0.30 m；连续行走参与窗口 6 cm，同一层地面收紧到 1.5 cm；向下直接生效抵消胶囊跨级，向上 1.6 m/s |
| 逐脚 IK | 整只脚送到支撑面 + 6 mm；抬/落共用 3 m/s 限速；IK 夹紧时补抬一次；胶囊跨级帧同帧抵消 |
| 坡面 | **先**把脚掌转到支撑面朝向，**再**重测并判接触/重基：不先转，趾/跟在 32° 坡上会虚报 ±8 cm |
| 坡脚/坡面接缝 | 三点法线不一致但跨度在一级台阶以内时，按“趾/跟两个支撑点的连线”定脚掌朝向；否则脚会按最高支撑点整脚抬起、坡面一侧悬空 |
| 凸屋脊/踏步棱 | 三点法线不一致且高度差超过一级台阶（或连线过陡）时不转：刚体脚只能踩在脊线上 |
| 摆动台阶 | 前方 0.22 m 有更高台阶时提前抬脚 +3 cm（用脚自己的支撑平面预测前方高度，坡面不会误触发）；不做水平踏面吸附 |
| 瞬移 | 胶囊单 tick 位移 >0.5 m 视为传送：接触闩锁、冻结平面、抬脚量整层复位 |
| 根/脚锁 | 不做支撑脚水平锁、不做踏面落脚规划、不做棱边脚掌俯仰 |

这不是 authored 楼梯动画；台阶上仍可能滑步、落在踏步边缘，摆动脚也可能从立面穿过一两帧。

冻结平面必须用**鞋底探针的世界支撑点**作锚，不能用 `FootContactPoint`。脚掌俯仰时
参考中点会比鞋底高出 7–8 cm（平地 Walk 的落脚相就够触发）；把它当锚点会把平面冻在
半空，随后 `frozenShift` 一直为正，整只脚被 IK 抬起来，表现为“一移动就浮空”。锚点
只决定平面的位置，逐 tick 的抬脚量仍按当前三个探针点到平面的距离取最大。

## 融合档的身体地面跟随（2026-11）

显示层接地只解决"脚摆在哪儿"；**身体高度**在融合档由内核的包含层扫掠决定，而包含层是胶囊，
它底部的球面与坡面 / 踏步棱接触时会把身体推开。两个症状因此都在位移层：

| 场景 | 机理 | 表现 |
|---|---|---|
| 坡面 | 球面切点比身体中线高 `r·(1/cosθ − 1)`（32° 时 5.4 cm）；剩余位移被投影到法线，水平分量每 tick 少 `sin²θ` | 6–7 cm、约 8 Hz 的高度极限环；32° 坡 400 tick 只走 2.3 m（平地 7.0 m）；支撑相 0% |
| 台阶 | 球面在踢面棱前 `√(r² − (r − rise)²)`（rise 0.18 时 0.275 m）就接触，法线随挤入变陡；越过 45° 后抬步判据不成立 | 身体被挤在棱上，沿踢面横向滑走（300 tick 原地不动、z 漂 0.6 m） |

修法是工业界的两条原语（Rapier `snap_to_ground`、Jolt `CharacterVirtual::stickToFloor`），
实现在宿主后端 `Cbl/Host/Backend/DemoHostCharacter`（`DemoGroundFollowConfig`），默认关闭、
融合 Demo 打开（`--no-ground-follow` 可 A/B）：

1. **可站立面与低障碍不进包含层阻挡**。法线 `n·up ≥ WalkableCos`（默认 cos45°）的命中按地面处理；
   命中点低于 `脚底 + 台阶高` 且往里一点有可站立顶面的，按"能跨过去的低障碍"处理。陡坡（>45°）、
   墙与高台照旧阻挡——低障碍判据必须做第二段向下探测，只看命中点高度会把 50° 坡也放过
   （陡坡的接触点同样贴近脚底，约 0.11 m）。

2. **身体竖向连续跟随（扫掠之后吸附，但按落差分档）**：从包含组下包络向上
   `Support.MaxStepHeight`、向下 0.45 m 探一次支撑面，再按落差决定怎么贴：
   * **落差在 ±4 cm 以内**（坡面在跟随状态下的单 tick 坡升，32° 冲刺也才 1.2 cm）→ **直接贴**；
   * **更大的落差**（踏面 / 台阶，一整级 0.15–0.30 m）→ 按 `FollowHalfLifeMilliseconds`（120 ms）
     **低通**，把一整级摊成一段连续上升。

   分档是必须的：一阶低通跟连续坡面有恒定滞后（速率 × 时间常数，32° 冲刺 4 cm），坡上身体会
   一直比坡面低、脚的接触判定整体失效（实测 22° 坡 contact 归零）；临界阻尼二阶跟随虽然对斜坡
   零稳态误差，但对单 tick 的踏面阶跃会过冲振荡。

   于是**身体是连续函数**、踏面是离散的：走楼梯时身体停在两级之间的线性过渡上，也就是**略低于**
   它中心所在的那一级——这正是"先把模型压进地面、再按每只脚的支撑面抬回来"里**埋**的那一半，
   埋的深度由低通给出，抬的量由逐脚 IK 给出（见 @ref FootGrounding）。脚不会跟着埋进去：
   每只脚各自探自己的支撑面，抬多少由它自己决定。

   命中点按命中平面的法线**投影回探针中心**：不投影时球面垂足落在坡的上坡侧，坡上身体系统性
   高 1 cm 量级。过渡期（探到踏面棱、法线不可站立）按"保持接地、高度不动"处理，判成离地会在
   下一帧走空中转落地分支、把一整级在单帧里吸上去（实测 420 tick 里 2 次 0.18 m 瞬移）。

地面跟随接管竖直之后，内核 `Slide` 的"抬满台阶高再重试"被关掉（`SlideConfig::MaxStepHeight = 0`）：
它会盲抬一整级，0.45 m 的障碍够不着也照样抬（身体被抬到半空再摔回来，实测单 tick 竖向瞬移
0.19 m），0.18 m 的台阶又多抬 0.12 m 再落回。两条路径同时开就会互相打架。

实测（60 Hz；"修复前" = 同一场景 `--no-ground-follow` 直行 400 tick，"修复后" = `--fused-terrain-probe`
直行 300 tick，两者起点相同、方向都是 +X）：

| 地形 | 修复前 | 修复后 |
|---|---|---|
| 平地 | 6.99 m | 5.20 m（300 tick 的期望值 5.35 m）；可见高度单 tick 5.6 mm |
| 12° 坡 | 6.68 m = 96% 平地 | 5.18 m = 99.6% 平地；身体 3.9 mm/tick（理想 3.8），可见 6.3 mm |
| 22° 坡 | 4.20 m = 60%，高度抖动 | 5.22 m = 100%；身体 7.3 mm（理想 7.2），可见 14.6 mm |
| 32° 坡 | 2.32 m = 33%，单 tick 高度 6–7 cm 极限环 | 5.22 m = 100%；身体 11.5 mm（理想 11.1），可见 18.5 mm |
| 0.18 m 楼梯（6 级） | 卡在踢面棱前（300 tick 原地不动、z 漂 0.6 m） | 爬到 1.08 m 平台；**身体单 tick 最大 39 mm**（修复前是一整级 180 mm） |
| 楼梯下行 | 一级 0.18 m 单 tick 落定 | 40 mm/tick（同一份低通） |
| 0.20 m 高台台阶 | 停在第 3 级 | 上到 1.20 m 台面（身体单 tick 最大 39 mm） |
| 0.45 m 障碍（冲刺） | 内核盲抬 0.30 m 后摔回（单 tick 竖向 0.174 m） | 挡在 13.40 m（面 − 半径），竖向阶跃 5.6 mm |
| 坡上 Idle（32°） | 不接地（180 tick 全部 grounded=0），身体被推开 | 高度 = 坡面 +1 mm、水平不漂、全程接地 |
| 50° 对照坡 / 墙 | 停在坡脚 / 墙面 − 半径 | 不变 |

同一段 300 tick 直行（`--auto-walk --spawn 4,0`，第 300 帧）：

| 修复前（`--no-ground-follow`） | 修复后 |
|---|---|
| ![before](Assets/ground-follow-stairs-before.png) | ![after](Assets/ground-follow-stairs-after.png) |

左边停在第一级踢面棱上（身体 0.28 m，低于踏面）；右边正常走到第 4 级踏面（0.72 m）。

坡面上（32°，修复后）脚掌贴坡面、身体沿坡抬升：

![slope](Assets/ground-follow-slope.png)

"可见高度" = 身体 + 显示根偏移，即玩家真正看到的角色高度：表里所有"一跳一跳 / 先陷进去再弹
出来"都以它为判据（`--fused-terrain-probe` 的 `maxVis`）。逐 tick 数值用
`CBL_FUSED_TRACE=1` 打开探针的 `FUSED_TRACE` 输出。显示根的三条规则见
[Architecture/Animation.md](../Architecture/Animation.md) 的"显示层接地"。

参数口径：`ProbeUp = Support.MaxStepHeight`（与支撑表 `StepMaxRaw` 同值，取
`LabMoveConfig::StepHeightMeters` = 0.30 m）、`ProbeDown` 0.45 m、落地容差 3 cm、
探针半径 2 cm、连续/离散分档 ±4 cm、跟随低通 120 ms、跟随下降限速 4 m/s、
摆动脚台阶净空前视 0.30 m。

## 测试

| 场景 | 断言 |
|---|---|
| 融合档坡面 | 单 tick 抬升 ≤ 2.5× 理想坡升 + 4 mm、**可见高度**≤ 2.5× 理想坡升 + 8 mm、高度 = 支撑面、水平位移 ≥ 平地 90%、吸附全程成立 |
| 融合档台阶 | 0.18 m 楼梯爬到 1.08 m、**可见高度单 tick ≤ 4 cm**、0.20 m 高台台阶上到 1.20 m；下楼梯单 tick 下落 ≤ 一级；墙面仍在 9.70 m 挡住 |
| 融合档高障碍 | 冲刺撞 0.45 m 障碍：挡在面 − 半径、身体不起坡、**可见高度阶跃 ≤ 4 cm**（回归"盲抬 0.30 m 后摔回"） |
| 0°–40° 上/下坡 | 脚掌朝向贴合坡面（权重 1.00）；支撑相残差 >4 cm 的帧 ≤15%、单帧 ≤0.15 m；根高度连续 |
| 坡面 Idle | 32° 坡上两脚完全贴面（pitch ≥0.90、残差 ≤3 cm） |
| 台阶上/下 | 支撑相残差 >4 cm 的帧 ≤15%、单帧 ≤0.15 m；重基帧可见高度单 tick ≤6 cm；腿伸直比 ≥0.60 |
| 平地走停 | 移动中支撑脚 Lift ≤4 cm；停下后 Lift ≤2 cm、SoleWorld 不高于支撑面 2.5 cm |
| 台阶边缘/窄梁 | 支撑平面来自实际接触 |
| 移动平台 | 脚锚跟随 |
| 墙/低 ceiling | 根偏移后穿透 ≤ skin |
| 陡坡 | 摩擦锥给出滑落 |
| 跳跃/落地 | 空中重基关闭；落地穿透 ≤ skin |
| 回放 | 根偏移与脚锁逐位复现 |

## 来源

- Rapier：<https://rapier.rs/docs/user_guides/rust/character_controller_snap_to_ground>
- Jolt：<https://jrouwe.github.io/JoltPhysicsDocs/5.5.0/struct_character_virtual_1_1_extended_update_settings.html>
- Unity：<https://docs.unity3d.com/Packages/com.unity.charactercontroller@1.3/manual/slope-management.html>
- UE Walkable Slope：<https://dev.epicgames.com/documentation/en-us/unreal-engine/walkable-slope-in-unreal-engine>
- Holden：<https://theorangeduck.com/page/code-vs-data-driven-displacement>
