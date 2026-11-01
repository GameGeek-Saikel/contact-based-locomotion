# 动画工程

外部证据与实现参考。

## 代码位移与数据位移

Daniel Holden 将任务拆成两个对象：

| 对象 | 作用 | 移动来源 |
|---|---|---|
| Simulation Object | 世界物理代理 | 代码、输入、物理 |
| Character Entity | 可见角色 | 动画数据 |

工程手段：

| 手段 | 做法 |
|---|---|
| 轨迹匹配 | Motion Matching 使用模拟对象的未来轨迹作为查询 |
| 直接同步 | 角色每帧对齐模拟对象 |
| 阻尼修正 | 角色以半衰期向模拟对象靠拢；位置与旋转分别调 |
| 速度夹紧 | 修正量按角色速度比例限制 |
| 偏差夹紧 | 位置/角度偏差设上限 |
| 脚锁 + IK | 支撑脚锚定世界点；IK 贴合 |

来源：<https://theorangeduck.com/page/code-vs-data-driven-displacement>

## 模拟骨

Holden 的生成方法：

1. 取上脊柱骨，投影到地面。
2. 用 Savitzky-Golay 平滑位置。
3. 取髋骨 forward，投影到地面并平滑。
4. 转成绕竖直轴的旋转。
5. 作为骨架根/模拟骨。

用途：让动画数据的根运动风格接近代码驱动的模拟对象。

## 脚锁

流程：

1. 脚进入接触，记录接触点。
2. inertializer 从动画脚过渡到固定接触点（零速度）。
3. 接触结束，过渡回动画脚。
4. 锁定点与动画脚距离超过阈值时解锁。
5. IK 将趾/跟钉到锁定点。
6. 附加：防穿地、脚趾弯曲。

来源：<https://theorangeduck.com/page/code-vs-data-driven-displacement>

## Inertialization

GDC 2018 *Inertialization: High-Performance Animation Transitions in Gears of War* 提出偏移 + 速度的过渡方式：

1. 切换时记录旧姿势相对新姿势的偏移与速度。
2. 偏移按半衰期衰减。
3. 速度差积分进偏移。
4. 新姿势继续播放。

UE 节点：`FAnimNode_Inertialization`。参考实现：`inertialize_pose_transition` / `inertialize_pose_update`。

来源：<https://gdcvault.com/play/1025331/>

### 过渡顺序与截断

| 项 | 实现 |
|---|---|
| PoseHistory 位置 | Inertialization 位于 PoseHistory 之前；历史记录最终姿势 |
| 连续切换 | `a.AnimNode.Inertialization.IgnoreDeficit` 控制过渡截断 |
| BlendTime | 按搜索率与切换频率调短 |
| 180 pivot | Character Pose / Continuing Pose 按通道选择；PoseHistory 每帧采样 |

来源：<https://forums.unrealengine.com/t/motionmatching/2593002>、<https://forums.unrealengine.com/t/motion-matching-heading-channel-issues-with-input-query-pose/2688884>

## 台阶与 Foot Placement

Foot Placement 以胶囊平面为基准；台阶会让脚部目标向下拉。生产做法：

1. 台阶下方放置简化碰撞平面，作为胶囊/Foot Placement 的基准。
2. 台阶网格使用复杂 trace 通道。
3. 每只脚从趾/跟分别 trace，取实际支撑面。
4. 台阶边缘使用脚掌前后点分别判定。
5. 台阶下行预判下一落点，释放脚锁后再切换支撑。

来源：<https://forums.unrealengine.com/t/footplacement-doesnt-work-well-on-stairs/2675526>

## 根运动制作

UE GASP 工作流：

1. 制作胶囊移动模型与手感。
2. 录制胶囊轨迹并导出。
3. 动画根运动按胶囊轨迹制作或修正。
4. 运行时轨迹由胶囊驱动，动画根运动进入账本。

来源：<https://forums.unrealengine.com/t/how-to-perfectly-align-animation-root-motion-with-the-movercomponents-trajectory/2746566>

## Motion Warping 与 Distance Matching

| 手段 | 作用 | 来源 |
|---|---|---|
| Motion Warping | 修改根运动，使动画终点/朝向对齐目标 | <https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-warping-in-unreal-engine> |
| Distance Matching | 按已走/剩余距离对齐动画播放位置 | <https://dev.epicgames.com/documentation/en-us/unreal-engine/distance-matching-in-unreal-engine> |

组合顺序：选段 -> warping / 距离对齐 -> 根运动账本 -> 脚锁 -> IK。

## 引擎时序

| 引擎 | 时序 |
|---|---|
| UE | 动画与移动在 `TG_PrePhysics`；最终位置查询在 `TG_PostPhysics` |
| Unity | `Animate Physics` 将动画锁到固定步；默认在 `Update` / `LateUpdate` 之间 |
| Godot | `mixer -> modifiers -> skeleton`；deferred 单次更新 |

共同模式：单向更新 + 延迟。

## 设计结论

- 代码位移与动画位移通过有界修正融合。
- 模拟骨对齐两边的运动风格。
- 脚锁用于支撑相脚部稳定。
- 过渡使用 inertialization；PoseHistory 记录最终姿势；连续切换使用 IgnoreDeficit。
- 动画搜索率与姿态求值率分离。
- 时序采用单向更新与 1 tick 延迟。
- 台阶使用简化碰撞面 + 复杂 trace + 逐脚查询。
- 根运动按胶囊轨迹制作；运行时进入 Coupling 账本。

场景与公开 bug 汇总见 [animation-industry-bugs.md](animation-industry-bugs.md)。
