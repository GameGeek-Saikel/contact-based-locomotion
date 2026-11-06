# 动画工程调研：场景、过渡与已知问题

本文件汇总 Motion Matching 的工业做法、公开 bug 与验证矩阵。

## 1. 工业做法

### Environment-aware Motion Matching

ACM TOG 2025，DOI 10.1145/3763334。

核心：

- 57 维特征：39 维查询特征 + 18 维环境特征。
- 角色足迹用 2D 椭圆表示，在 20 / 40 / 60 帧的未来位置生成三个椭圆。
- 每个候选计算椭圆到障碍物的距离，用 log-barrier 罚函数抬高代价。
- 根运动由动画数据驱动；独立目标轨迹配合 foot lock 使用。
- height feature 用两个实数记录椭圆的垂直范围，用于低 ceiling、跳跃、蹲伏。
- 高层控制：Responsiveness、Continuity、Evasion、Anticipation。

来源：<https://ar5iv.labs.arxiv.org/html/2510.22632>

### Long-Horizon Motion Matching

IEEE Access 2023，DOI 10.1109/ACCESS.2023.3240589。

核心：

- 标准 MM 评估当前状态与当前输入；长时程版本递归搜索多个未来层级。
- 目标函数最小化更长区间的总距离。
- 查询由用户路径修正，处理路径速度/方向突变。
- 适合路径跟随、提前转向、提前减速。

来源：<https://hanyang.scholarworks.kr/handle/2021.sw.hanyang/182533>

### UE5 Pose Search / GASP 工作流

- 先制作胶囊移动模型与手感。
- 录制胶囊轨迹并导出。
- 动画根运动按胶囊轨迹制作或修正。
- PoseHistory 采样每帧；Trajectory 输入来自胶囊。
- Character Pose 与 Continuing Pose 作为查询来源；180 pivot 对两者敏感。
- Pose Search 提供 Pose Jump Threshold、Reselect History、Search Throttle、Inertial Blend。

来源：<https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-matching-in-unreal-engine>

## 2. 公开 bug 与处理

| 场景 | 现象 | 根因/处理 | 来源 |
|---|---|---|---|
| 台阶 Foot Placement | 角色被向下拉 | Foot Placement 基于胶囊平面；台阶使用简化碰撞面 + 复杂 trace；或 Control Rig 预测下一落点 | <https://forums.unrealengine.com/t/footplacement-doesnt-work-well-on-stairs/2675526> |
| 墙面穿透 | 骨骼穿墙，胶囊仍在墙内 | 胶囊是实际碰撞体；骨骼网格需要碰撞通道或放大胶囊；5.5 已知问题 | <https://forums.unrealengine.com/t/motion-matching-mesh-ignores-walls/2264940> |
| 第一人称贴墙 | 头/相机穿墙 | 球体 trace、输入取消、网格碰撞通道 | <https://forums.unrealengine.com/t/character-clipping-through-walls-game-animation-sample/2542812> |
| 原地转身 | 脚滑 | AI 直接改朝向；动画根运动接管转向，补充 turn-in-place 片段 | <https://forums.unrealengine.com/t/motion-matching-turn-in-place-sliding-feet/2266041> |
| 斜向 strafe | 45°/135° 片段选择异常 | 速度方向 vs 输入方向；Heading/Trajectory 通道权重与采样 | <https://unreal2.epic-prod-us2.discourse.cloud/t/motion-matching-pose-search-schema-settings-for-strafing/2004054> |
| Inertialization | 混合时间缩短、pop | 连续切换截断过渡；`a.AnimNode.Inertialization.IgnoreDeficit`；PoseHistory 放在 Inertialization 之后 | <https://forums.unrealengine.com/t/motionmatching/2593002> |
| Pose Search 查询翻转 | 180° 转身后查询反向 1 帧 | Transform History / Pose History 的 delta time 偏差；5.6 修复方向 | <https://forums.unrealengine.com/t/posesearch-query-is-flipped-180-degrees-1-frame-after-a-capsule-actor-rotation-happens/2663999> |
| 停止动作 | stop 片段快速跳回 idle | 需要 FootSpeed / RootSpeed 曲线与 PoseSearch phase notify | <https://forums.unrealengine.com/t/how-do-i-make-stop-motions-smoother-with-motion-matching-like-gasp/2679156> |
| Heading / 180 pivot | 左右 pivot 选择错误 | Character Pose vs Continuing Pose；trajectory 采样粒度 | <https://forums.unrealengine.com/t/motion-matching-heading-channel-issues-with-input-query-pose/2688884> |
| 攀爬 / montage | 攀爬动画与 locomotion 冲突 | locomotion 与 montage 权限切换；Coupled 模式与事件窗口 | <https://forums.unrealengine.com/t/motion-matching-interfering-with-clamber-animation/1963093> |
| 斜坡 warping | 落地动画突变 | Slope Warping 与 landing 动画叠加；warping 目标分阶段 | <https://forums.unrealengine.com/t/slope-warping-breaks-landing-animations/2653928> |
| 根运动对齐 | 根运动与胶囊轨迹偏差，脚滑 | 胶囊移动模型先定稿；导出轨迹；动画根运动贴合胶囊 | <https://forums.unrealengine.com/t/how-to-perfectly-align-animation-root-motion-with-the-movercomponents-trajectory/2746566> |
| 传送旋转 | 传送后朝向过渡成转身 | Offset Root Bone 的 rotation mode；传送时切换 Release/Accumulate | <https://forums.unrealengine.com/t/topic/2705860> |
| 武器碰撞 | 角色被物理力推走 | 多个物理碰撞源；碰撞通道或 query-only | <https://forums.unrealengine.com/t/character-moving-sideways-only-when-equiping-weapon/2634691> |

## 3. 场景矩阵

| 场景 | 当前设计 | 扩展实现 |
|---|---|---|
| 上台阶 | 先埋后抬表 | 台阶数据库、台阶边缘、逐脚复杂 trace、简化碰撞面 |
| 下台阶 | 脚释放规则 | 下降预测、落点选择、边缘 foot lock |
| 侧向移动 | 27 维脚特征 | 速度/输入方向、斜向/交叉步标签、strafe 权重、根骨轴校验 |
| MM 预测 | 0.2–1.2 s 查询 | 长时程递归、查询侧碰撞截断/贴墙、输入延迟补偿 |
| 环境碰撞 | 支撑平面 | 2D 足迹、height feature、低 ceiling、窄走廊 |
| 过渡 | inertialization | PoseHistory 顺序、IgnoreDeficit、连续切换截断 |
| 根运动 | Coupling 账本 | 胶囊移动模型 -> 轨迹导出 -> 动画根运动贴合 |
| montage | Coupled 模式 | 权限优先级、事件窗口、MM 覆盖抑制 |
| 第一人称 | 胶囊 | 头/相机/网格碰撞通道、贴墙输入取消 |
| 数据 | 接触标注 | FootSpeed/RootSpeed/Phase 曲线、PoseSearch notify、镜像/根骨轴校验 |

## 4. 验证计划

| 阶段 | 内容 |
|---|---|
| 数据 | 台阶、侧移、交叉步、180 pivot、急停、落地、窄梁、低 ceiling |
| 指标 | 脚滑、穿透、悬空、根高度、IK 可达、切换次数、搜索耗时 |
| 搜索 | 环境特征、障碍罚函数、长时程查询、height feature |
| 过渡 | PoseHistory 顺序、Inertialization 连续切换、montage 权限 |
| 根运动 | 胶囊轨迹 -> 根运动制作 -> 账本对账 |
| 碰撞 | 胶囊、网格、头/相机、武器通道 |
| 回放 | 动画状态、账本、过渡、脚锁 |

## 5. 证据范围

| 来源 | 覆盖 |
|---|---|
| Environment-aware MM 论文 HTML | 方法、特征、罚函数、高层控制 |
| Long-Horizon MM 摘要页 | 递归搜索与查询修正 |
| UE 官方文档 | Pose Search、Motion Matching、Inertialization |
| Epic 论坛与支持回复 | 台阶、墙面、转身、侧移、过渡、根运动 |
| GDC Vault 摘要 | For Honor、TLOU2、EA |

扩展阅读：GDC 全文、UE Pose Search/Animation Warping/Foot Placement 源码、Long-Horizon 论文全文、DReCon 物理驱动动画。

## 6. 研究结论

- Motion Matching 负责选择；环境碰撞与预测需要显式进入代价函数与查询。
- 台阶需要简化碰撞面 + 复杂 trace + 逐脚支撑；Foot Placement 以胶囊平面为基准时出现下拉。
- 侧向移动依赖速度/输入方向、斜向标签与通道权重。
- 过渡需要 PoseHistory 顺序、Inertialization 截断策略与 montage 权限。
- 根运动需要胶囊移动模型与动画制作管线共同保证。
- 第一人称与贴墙需要网格/头/相机碰撞通道。
