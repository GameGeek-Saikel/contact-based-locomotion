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

## 测试

| 场景 | 断言 |
|---|---|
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
