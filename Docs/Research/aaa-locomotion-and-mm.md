# 3A 移动动画与 Motion Matching 研究

本文记录外部 3A 动画/MM 资料对当前 Lab 方向补全的结论。重点是：Motion Matching 是检索器，不是动作生成器；没有高质量方向动作库，MM 只会更快地选出错误姿势。

## 结论先行

当前项目的错误不是“MM 参数没调好”，而是输入数据不成立：

- UAL1 只有前向 in-place 基础片段；
- 我们用时间反转、髋部旋转、两骨 IK 程序化造出 Back/Strafe；
- 这些片段没有 authored 支撑相、没有正确 root motion、没有方向性步伐；
- MM 只能从数据库里选帧，所以它只能选出“看起来像侧移的走路帧”。

这正是 3A 项目不会采用的做法。3A 的顺序是：

1. 先有覆盖完整的方向动作库（Start / Loop / Stop / Pivot / Turn，8 向，走/跑/冲刺）；
2. 动作带 root motion、足部接触相、sync marker / distance curve；
3. 再建立 Pose Search / Motion Matching 数据库；
4. 最后用查询轨迹 + 姿态代价选帧，用 inertialization 过渡。

## Motion Matching 的实际结构

Epic 的 Motion Matching 文档描述的是 query-based pose selection：

- Pose Search Schema 定义查询通道；
- 默认 locomotion schema 包含 Trajectory Channel 和 Pose Channel；
- Pose Channel 默认采样左右脚骨骼；
- Database 存动画姿态/特征，运行时按查询选择最接近的姿态；
- 增加数据库里的动画数据可以直接提高覆盖与保真度，而不需要增加状态机转移逻辑。

因此，“数据库里没有侧移”时，MM 不可能凭空生成侧移。

参考：

- https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-matching-in-unreal-engine
- https://dev.epicgames.com/documentation/en-us/unreal-engine/game-animation-sample-project-in-unreal-engine

Epic 的 Game Animation Sample 是官方参考实现，不是“只靠 MM 节点”的 demo。它依赖完整的动画数据、IK Rig / Retarget、Pose Search Database 与 Motion Trajectory。

## For Honor / Ubisoft 的 MM

Simon Clavet 的 GDC 2016 分享给出的核心是：

- 大量未编辑 mocap 数据 + 暴力匹配；
- 运行时比较“角色当前状态”和“未来轨迹”；
- 用连续轨迹/姿态匹配选择下一帧，而不是维护海量 transition；
- 视觉质量来自 mocap 密度和动作覆盖，不是来自过渡权重。

参考：https://www.gameanim.com/2016/05/03/motion-matching-ubisofts-honor/

## Lyra 的方向动作规范

Lyra locomotion 美术规范给出了非常具体的要求：

- 所有 locomotion 动画都制作 Root Motion；
- 命名规范包含角色、武器、步态、方向、Start/Loop/Stop；
- 每个方向都需要 Start / Loop / Stop，不能只做一个循环；
- Loop 动画至少形成两对左右脚 sync marker；
- Loop 的起始帧不必严格衔接 Start，结束帧也不必严格衔接 Stop；
- 因为运行时不一定直接使用 root motion，需要和动画师确定 Loop 基础速度，运行时再在 0.8–1.3 范围内缩放；
- Stop 动画前 50% 左右用于停步，后半段进入 Idle；root 在最后归零；
- Pivot 需要至少两对 LR marker；
- IK 骨骼 ik_foot_l/r、ik_hand_l/r 需要跟随对应骨骼并有动画数据。

参考：https://banming.github.io/GameEngine/Unreal/animation/LyraLocomotionAnimation.html

这套规范直接说明：只做一段 5 个关键姿态的 Walk_Loop_StrafeL 不够，更不用说用 IK 从 Walk 旋转出来的侧移。

## 脚滑的根因

UE5 Motion Matching 的 start/stop/pivot 诊断资料把脚滑定义为：

> 移动距离与动画时间不一致；通常是缺少 planted-foot 姿态、distance curve 不匹配，或停止/转向时数据库覆盖不足。

常见错误修法是加长 blend、加 inertialization，但这些只能掩盖问题，不能修复接触。

参考：https://www.seeles.ai/resources/blogs/unreal-motion-matching-pose-search-guide

这也解释了当前 Contact Sheet 里看到的现象：

- 支撑脚没有锁在世界空间；
- 步幅和动画时间不匹配；
- 没有 contact / down / passing / up 的支撑相；
- 抬脚没有 toe clearance；
- 骨盆重心没有真正移到支撑脚上方。

## 对当前项目的行动结论

### 不能继续做的

- 不能再用 UAL1 前向片段做时间反转/髋部旋转/IK 造方向变体，并称其为 3A 方向资产。
- 不能只改 MM 权重、blend 时间或 foot lock 参数来掩盖缺失的方向动作。
- 不能拿一个 5-key 的手 K 侧移作为完整方向集。

### 可以做的

1. 内容优先：引入/制作完整的方向动作库。
   - 最低覆盖：Walk / Jog / Sprint × Forward / Back / StrafeL / StrafeR；
   - 每类至少 Start / Loop / Stop；
   - 最好有 Pivot / Turn180 / TurnInPlace；
   - 全部带 root motion、足部接触和 sync marker。
2. 授权与来源：
   - Epic Game Animation Sample（UE 许可，需确认项目分发方式）；
   - 商业 mocap 包 / 自录 mocap；
   - AI 动作生成（MDM / MotionGPT 类）后做 retarget 与人工清理；
   - 不建议直接把 Mixamo 资产作为 3A 基准提交，需先核对许可与风格。
3. 手 K 只做垂直切片：
   - 先做一段 Walk_StrafeL 的 contact/down/passing/up blocking；
   - 用世界空间脚目标锁定支撑脚；
   - 加骨盆重心转移、躯干反向侧倾、手臂反向摆；
   - 逐帧渲三视图，检查脚底接触和滑步；
   - 通过验收后再扩展，不是先批量生成 9 段。

### 验收门槛（方向片段）

- 支撑脚在 contact 相内不滑（脚底世界位置漂移 < 1 cm）；
- 摆动脚有明确 toe clearance（> 2 cm），落地前脚掌不穿地；
- 骨盆重心在支撑脚上方，躯干有反向平衡；
- 动画位移与速度曲线一致（distance curve / root motion）；
- Loop 首尾姿态和 foot phase 连续；
- 至少两对左右脚 sync marker；
- Blender 三视图 + 引擎内 foot lock 截图双重验收。

## CC0 资产调研（2026-10）

结论：**“CC0 + 真正 3A 级 + 完整 8 向 locomotion”目前基本不存在。** CC0 动作库大多是风格化/低模或只覆盖前向移动；3A 动作库通常有 UE/商业许可。

| 来源 | 许可 | 内容 | 结论 |
|---|---|---|---|
| Quaternius UAL Standard（当前项目使用的免费版） | CC0 | 46 个动画，只有前向 Walk/Jog/Sprint 等，没有 Strafe/Back 循环 | 残缺的正是方向片段 |
| Quaternius UAL Source / PRO（付费版） | CC0 | 120+ 动画，官方描述包含 “Locomotion in 8 directions” | 最接近需求的合法 CC0 来源，但需要购买/取得 Source |
| Quaternius UAL 2 Standard / Source | CC0 | 130+，偏战斗/跑酷/农业/僵尸，免费版 42 个 | 不是方向 locomotion 的主要补全 |
| KayKit Character Animations | CC0 | 133 个风格化动画，包含 Dash Front/Back/Left/Right，但没有连续 Strafe/Back locomotion 循环 | 风格化，不是 3A |
| Cinevva Free Animation Library | 基于 Quaternius UAL 的 CC0 动作 | 260 个动作，可在线 retarget；导出 GLB 需要 Standard/Pro 计划 | 可能含方向动作，但依赖其服务/账号 |
| CMU Motion Capture Database | 非 CC0；可商用、不可直接转售数据 | 2605 trials，真实 mocap，有走/跑/转身 | 质量可用但需 retarget，许可不是 CC0 |
| Epic Game Animation Sample | UE 许可，非 CC0 | 500+ AAA 动作 | 质量最高，但不能作为 CC0 资产提交 |
| Mixamo | Adobe royalty-free，非 CC0 | 有 Strafe/Back，但许可与再分发需核对 | 不能当作 CC0 基准 |

关键事实：**CC0 是版权许可，不等于免费获取。** Quaternius 的 Source/PRO 版是付费的，但购买后仍是 CC0，可以合法用于本项目。当前免费 Standard 版缺少的正是付费版里的方向 locomotion。

参考：

- Quaternius UAL: https://quaternius.com/packs/universalanimationlibrary.html
- Quaternius UAL Godot Standard: https://store.godotengine.org/asset/quaternius/universal-animation-library/
- KayKit Character Animations: https://kaylousberg.com/game-assets/character-animations
- Cinevva Free Animation Library: https://app.cinevva.com/tools/animations
- CMU Motion Capture Database: http://mocap.cs.cmu.edu/
- Epic Game Animation Sample license note: https://www.cgchannel.com/2024/06/get-500-free-game-ready-animations-for-use-in-unreal-engine/
- Mixamo FAQ: https://helpx.adobe.com/creative-cloud/faq/mixamo-faq.html

## 复刻边界（clean-room）

公开 viewer 可以作为**视觉参考**，但不能把 viewer 包里的 Source 动画、网格或关键帧数据解包后改名使用。

允许：

- 观看公开 viewer，记录节奏、方向、接触相和过渡结构；
- 在 UAL1 骨架上自己重新摆关键姿态、自己设置 root motion 和脚部目标；
- 用公开的免费 CC0 片段，遵守其许可。

不允许：

- 从 PCK/GLB/FBX 中提取付费 Source 动画并改名；
- 复制 Source 的关键帧数据、曲线或网格；
- 把 viewer 的付费资源提交到本仓库。

复刻八向过渡需要先拿到“参考表现”，再自己重做动作。建议至少录下：

1. Idle → 八个方向的起步；
2. 八个方向 Loop 的脚步与躯干姿态；
3. 方向 A → 方向 B 的换向；
4. 各方向 → Idle 的制动；
5. 45°/90°/135°/180° 的转身或 pivot。

## 引用

- Epic, Motion Matching in Unreal Engine: https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-matching-in-unreal-engine
- Epic, Game Animation Sample Project: https://dev.epicgames.com/documentation/en-us/unreal-engine/game-animation-sample-project-in-unreal-engine
- Lyra Locomotion Animation Art Guidelines: https://banming.github.io/GameEngine/Unreal/animation/LyraLocomotionAnimation.html
- GameAnim, Motion-Matching in Ubisoft's For Honor: https://www.gameanim.com/2016/05/03/motion-matching-ubisofts-honor/
- SEELE, UE5 Motion Matching Starts, Stops, and Pivots: https://www.seeles.ai/resources/blogs/unreal-motion-matching-pose-search-guide
- Ubisoft La Forge, Learned Motion Matching (ACM TOG): https://dl.acm.org/doi/10.1145/3386569.3392440
- Daniel Holden, Motion-Matching reference implementation: https://github.com/orangeduck/Motion-Matching
- Ubisoft, La Forge Animation Dataset: https://github.com/ubisoft/ubisoft-laforge-animation-dataset
