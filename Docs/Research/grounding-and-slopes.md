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

Animation Lab 没有台阶专用片段，只在显示姿态上做保守修正：

| 项 | 实现 |
|---|---|
| 平地 / Idle | Idle 也逐脚修正；平地误差 ≤1.5 cm 时不动；中心高于最低脚 >3 cm 时才下压根 |
| 支撑脚 | 只按脚底射线的竖直误差做上下 IK（>1.5 cm）；无水平/根 |
| 穿透 | 只修脚底参考点实际穿透；竖直抬脚，立即上、低通回落；不碰根/水平 |
| 坡面 | 脚离坡面很近或已穿透时，按脚局部 up 对齐支撑法线旋转脚掌 |
| 摆动台阶 | 只做竖直净空，不做水平踏面吸附 |
| 根/脚锁 | 不做根重基、不做支撑脚水平锁 |

这不是 authored 楼梯动画；台阶上仍可能悬空/滑步/落在踏步边缘。

## 测试

| 场景 | 断言 |
|---|---|
| 0°–40° 上/下坡 | 脚穿透 ≤ skin；支撑脚悬空 ≤ 2 cm；根高度连续 |
| 台阶上/下 | 两脚贴面；骨盆居中 |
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
