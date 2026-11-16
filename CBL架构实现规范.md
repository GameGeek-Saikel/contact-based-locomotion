# CBL 内核规范

本规范定义 `Cbl/` 的职责、单帧流水线、状态/接触/冲量/时间契约与验收。动画运行时与协同层见 [Docs/Architecture/Animation.md](Docs/Architecture/Animation.md)、[Docs/Architecture/Coupling.md](Docs/Architecture/Coupling.md)。

## 1. 核心命题

Kernel 负责身体位移权威：状态、意图、冲量、接触门控、积分与 collide-and-slide。`CanonicalState` 是位移的唯一真值来源。

## 2. 流水线

### 2.1 模块

| 模块 | 职责 | 接口 |
|---|---|---|
| `InputCapture` | 采样、归并、量化 | `NormalizedInput Poll(dt)` |
| `IntentResolver` | 意图解析与缓冲 | `MotionIntent Resolve(...)` |
| `StateAuthority` | 状态层仲裁与授权 | `AuthorityGrant[] Arbitrate(...)` |
| `ImpulseSolver` | 冲量、门控、预算、积分、扫掠 | `MomentumState Step(...)` |
| `ContactSystem` | 探针、去抖、快照、力加总 | `ContactSet Probe(...)` / `ContactWrench Sum(...)` |
| `DataLayer` | LDF 只读查询 | `LdfDocument` |
| `ConsistencyTest` | 回放、仲裁顺序、内核测试 | 测试入口 |

### 2.2 数据流

| 边界 | 数据 |
|---|---|
| 意图 -> 权威 | `MotionIntent` |
| 权威 -> 求解 | `AuthorityGrant` |
| 求解 -> 动画 | `MomentumState` + `ContactSet` + 未来轨迹 |
| 动画 -> 求解 | `CollisionSnapshot` + `MotionReport`（1 tick） |
| 动画 -> 权威 | `AnimGaitState`（1 tick） |

### 2.3 决策

| # | 决策 |
|---|---|
| D1 | 运动学 collide-and-slide + 冲量速度模型 |
| D2 | 接触层与包含层分离 |
| D3 | 包含层按状态选择固定形状组 |
| D4 | 动画回馈过量化和 1 tick 闩锁 |
| D5 | 意图每 tick 计算；门控作用于权威 |
| D6 | 多接触力旋量加总作为可选模块 |

## 3. 命名

类型、函数、变量、常量使用 PascalCase。布尔变量使用语义名。参数使用 `In` / `Out` / `InOut` 前缀。宏使用 `CBL_` 前缀。

## 4. 单帧执行

~~~
1. 采集 -> NormalizedInput
2. 归并 + 量化 -> MotionIntent
3. 读取 CollisionSnapshot
4. 仲裁 -> AuthorityGrant
5. 冲量求解
   5.1 J_medium
   5.2 J_forced
   5.3 ContactBudget
   5.4 J_int = Σ J_k
   5.4b 通道锚点驱动
   5.5 能量预算投影
   5.6 积分
   5.7 collide-and-slide
   5.8 TeleportEvent
   5.9 角动量更新
   5.10 量化回写 + 周期重锁
6. 写 CollisionSnapshot
7. 动画求值 -> AnimGaitState（下一 tick 生效）
~~~

## 5. 客户端一致性

### 5.1 假设

| # | 假设 |
|---|---|
| A1 | `Step()` 为纯函数 |
| A2 | 固定步长 |
| A3 | 固定迭代顺序，tie-break 使用 actId |
| A4 | 每 tick 一个只读输入快照 |
| A5 | 求解器只读 CollisionSnapshot |

### 5.2 验收

| # | 判据 |
|---|---|
| D1 | `Step()` 为纯函数 |
| D2 | 相同输入产生相同状态序列 |
| D3 | 渲染帧率与画质设置独立 |
| D4 | 仲裁结果与注册顺序独立 |
| D5 | `Cbl/` 在与引擎解耦的环境编译并跑完整测试 |

### 5.3 范围

跨编译器逐位一致由定点路径承担。网络同步与回滚重放由网络层承担。跨机一致由定点路径承担。

## 6. 动量内核

### 6.1 冲量积分

~~~
J = J_medium + J_forced + J_int
v' = v + J / m
~~~

积分按瞬时冲量、持续加速度、隐式阻尼分解；位置使用梯形积分。

### 6.2 状态表示

`CanonicalState` 为 48 字节定标整数，包含位置、速度、朝向、角速度与保留字段。状态为值语义。

### 6.3 转向约束

转向加速度由 `TurnConstraint` 曲线给出：`a(v) = A0 + A1*v + A2*v^2`。曲线取值覆盖设计目标速度。

### 6.4 空中转向

空中意图使用独立系数；水平速度按空中加速度上限调整。

### 6.5 朝向转向

朝向由独立通道或角动量通道驱动；角速度上限由 `AngularAuthority` 给出。

## 7. 能量预算

### 7.1 投影式预算

主动冲量满足 `ΔE <= P * dt`。投影顺序：制动优先，其次转向，最后加速。

### 7.2 量化参数

能量与功率使用附录 A 的量子。冲量与功率在状态边界量化。

### 7.3 积分器精度

浮点路径使用逐项精确分解；定点路径全程整数。恒定加速度下梯形积分与解析解一致。

### 7.4 守恒账本

`EnergyLedger` 记录主动做功、被动做功、介质做功与耗散。每 tick 校验 `ΣW_ext` 与能量变化。

### 7.5 搜索器攻击

`SearcherAttack` 用确定性搜索检查授权伪造、预算越界、接触伪造与非有限输入。验收阈值见 §18 S6。

## 8. ImpulseProfile

### 8.1 字段

| 字段 | 内容 |
|---|---|
| `FMaxNewtons` | 主动力上限 |
| `VTargetMps` | 目标速度 |
| `PMaxWatts` | 功率上限 |
| `ChargeSeconds` | 蓄力时长 |
| `CooldownSeconds` | 冷却 |
| `Budget` | 预算 scope |
| `GateMask` | 门控掩码 |
| `HoldMode` | 蓄力曲线族 |

### 8.2 蓄力

`charge = clamp01(t_hold / t_max)`。方向输入归零时蓄力清零。

### 8.3 地面加速

`a = min(F_max/m, (v_target - v)/dt)`。结果沿意图方向。

### 8.4 holdMode

| 模式 | 曲线 |
|---|---|
| Instant | 立即满值 |
| Ramp | 线性上升 |
| Ease | 平滑上升 |

### 8.5 换算

设计参数按质量、目标速度与时间换算为力/冲量；换算结果写入 LDF。

## 9. 接触、发力与牵引

### 9.1 三层职责

| 层 | 职责 |
|---|---|
| 接触层 | 地面判定、支撑、发力、摩擦 |
| 包含层 | 阻挡与位置非穿透 |
| 介质层 | 重力、浮力、阻力、介质摩擦 |

### 9.2 SubBody

`SubBody` 描述探针形状、`contactKind`、`role`、骨骼绑定与局部变换。形状支持 Sphere、Capsule、Box、ConvexHull。

### 9.3 包含层

`ContainmentProxy` 为按状态选定的凸体组。默认 `stand = 1`（根固定躯干胶囊）。包含层 skin 为离散化常量 6 mm。

### 9.4 接触预算

`N_k = (m * g / C) * cos(theta_k)`，`C` 为参与接触数。摩擦锥：`|Jt| <= mu * Jn`。参与集使用两帧迟滞。站/滑由 `tan(theta) <= mu` 判定。适用域：平地、单一坡面、法线方向一致的接触集；异质法线由 Stage A 约束求解扩展。数学审计见 [Docs/Research/kernel-math-audit.md](Docs/Research/kernel-math-audit.md)。

#### 9.4.1 法向 / 切向分解

接触点的局部标架：`n_k` 指向角色一侧（单位向量）；`t` 是意图方向在切平面上的单位投影；`b = n × t`。`up` 是参考上方向，`cos(theta_k) = n_k · up`，`t_z = t · up`。

1. **载荷**：`N_k = (m·g/C)·cos(theta_k)`，只分配给已确认、`SupportCapable`、法线朝 up 的接触；`Sum(N_k) = m·g·cos(theta)`。
2. **法向**：`J_n,k = N_k·dt + (m/C_geo)·max(0, -v_n,k)`，沿 `n_k` 作用；`C_geo` 是几何有效接触点数；接触只推、不拉。
3. **切向需求**：`a_t = a_servo + g·t_z`。`a_servo` 只处理"沿切平面的目标速率 - 当前切向速率"的残差；`F_t = m·a_t`，按 `N_k / Sum(N_k)` 分给支撑点。
4. **摩擦锥**：先在分配前按总静摩擦锥封顶 `F_t <= 0.98·mu_s·Sum(N_k)`，再逐点按 `mu_s·N_k` 封顶。粘着时 `J_t,k = F_t,k·dt`；超锥时 `J_t,k = mu_k·N_k·dt`，`F_slip = F_t - J_t/dt` 进腿、不进身体。
5. **方向**：主动冲量沿 `t`（含 `t_z`）施加，不得沿水平方向施加。水平冲量落在切平面内的分量只有 `F_h·cos(theta)`，法向分量会被支撑约束吃掉。
6. **重力前馈**：`a_ff = g·t_z` 抵消重力切向分量，**不随推进蓄力缩放**；只在至少一个几何接触存在时施加。上坡 `t_z > 0`，下坡 `t_z < 0`（重力帮忙，伺服只制动）。
7. **身体约束**：`v <- v - min(0, v·n)·n`；切向速度原样保留。**不得**把切向速率归一化回入射值——那是支撑面凭空做切向功。平坡入射的非弹性速率损失由驱动在后续 tick 补回。
8. **台阶**：踏面 `n ≈ up`、`t` 水平；法向冲量吸收重力与落地，切向冲量水平。上台阶的 `Delta h` 是约束位移，做功能 `W_lift = m·g·Delta h` 记入支撑账本；棱（`n` 不可站立）不参与切向驱动。
9. **载荷转移**：预算的 `LoadShare` 按所有接触点均分体重；只有支撑脚能发力时，宿主必须把未参与发力的接触份额按 `N_k` 比例转移给支撑脚，否则静摩擦锥只有一部分体重。转移倍率封顶 4。
10. **能量**：支撑只做法向约束、不做切向功；`W_lift` 与 `J_n` 入账。主动通道仍受 §7 的功率预算投影。

适用域：单一坡面、台阶踏面、法线方向一致的接触集。异质法线的多接触力平衡 / 力矩平衡仍按 §9.9 的 Stage A。实测边界与验收口径见 [grounding-and-slopes.md](Docs/Research/grounding-and-slopes.md) 的"上坡切平面驱动"一节。

### 9.5 接触驱动型与介质驱动型

接触驱动型使用支撑与摩擦推进。介质驱动型使用介质推进（飞行、水生、悬停）。

### 9.6 地形牵引混合

`B_eff = B_actual + alpha * (B_design - B_actual)`。`alpha` 由材质与模式给出。

### 9.7 逐接触子体地面判定

逐子体向下扫掠，输出 `stepMax`、`stepDown`、`proxyBottomZ`、`proxyBottomOffset`、`slopeOK`、`tiltMax`、`tiltRate`、`proxyFollowRate`。身体高度目标按推进相载荷份额加权。

### 9.8 攀爬锚点

`ContactKind.Anchor` 使用关卡提供的锚点面；锚点带迟滞窗口。

### 9.9 力旋量加总

`J_int = Σ J_k`，`tau_int = Σ r_k x J_k`。当前实现：C ≤ 3 使用 O(C) 加总 + 逐点锥投影。C ≥ 4 的 QP/LCP 列入 Stage A，目标包含力平衡、力矩平衡与互补条件。

### 9.10 LocomotionPattern

`LocomotionPattern` 包含 `kind`、`gait`、`thrustMap`、`gate`、`supportPolicy`、`channelRoles`、`balance`、`angular`、`v_target`、`F_max`、`P_max`、`alpha`、介质参数。

### 9.11 转向与角动量

推力差产生偏航力矩。单足推力受牵引预算限制。

### 9.12 平衡约束

`BalanceConstraint: None | SupportPolygon | CapturePoint`。

### 9.13 设计数据入口

上行量白名单：

| 上行量 | 用途 |
|---|---|
| `contactFlags` | 接触门控 |
| `groundPlane[]` | 逐通道地面 |
| `plantedPoint` | 位移一致性校验 |
| `balanceProjection` | 失稳判定 |
| `contactChannels` | 离线接触相位 |
| `footPhase[]` | 逐通道摆动/支撑 |
| `channelAnchors[]` | 推进相世界锚点 |

`MotionReport` 扩展字段见 [Docs/Architecture/Coupling.md](Docs/Architecture/Coupling.md)。

### 9.14 姿态稳定契约

`e_pose = 动画目标姿态 - 物理姿态`。`e_pose` 超阈值时降低平衡约束或切换耦合档。

## 10. 状态权威与仲裁

### 10.1 四层状态

| 层 | 内容 |
|---|---|
| L0 | 输入 |
| L1 | 意图 |
| L2 | 权威 |
| L3 | 求解 |

### 10.2 解析语义

`AuthorityGrant` 包含线动量、角动量、发力权、预算与门控。仲裁按 priority 降序、actId 升序。

### 10.3 规则

| # | 规则 |
|---|---|
| R1 | priority 高者先得 |
| R2 | 同 priority 按 actId 升序 |
| R3 | 门控按权限集合过滤通道 |
| R4 | 预算按 scope 合并 |

### 10.4 测试

`AuthorityArbitrationTest` 覆盖顺序、冲突、门控与预算。

### 10.5 移动技能

技能清单以 LDF 表达；同一骨架挂多个 `LocomotionPattern`。

### 10.6 设计意图参数

意图参数包含目标速度、方向、转向、蓄力、跳跃、冲刺。

## 11. 输入

### 11.1 五段流水线

采样 -> 去噪 -> 归一化 -> 参照系变换 -> 归并。

### 11.2 设备归一化

摇杆死区与平方曲线；数字输入映射为 0/1。

### 11.3 参照系

输入按相机/世界参照系转换；最终写入 `MotionIntent`。

### 11.4 空中与地面意图

空中与地面使用同一 `MotionIntent` 结构；求解器按模式选择响应。

### 11.5 实现清单

`InputMerge.cpp`、`InputSnapshot.h`、`Intent.h`。

### 11.6 预输入与宽容窗口

输入缓冲窗口以 tick 计；窗口参数写入 LDF。

### 11.7 输入快照

每 tick 生成只读 `InputSnapshot`（8 字节）。

### 11.8 数字输入的动画前置要求

数字输入在动画层映射为启动/停止/转向事件；事件时间写入 LDF。

## 12. 移动前后摇时间轴

### 12.1 连跳配方

跳跃由前摇、空中、落地三段组成；`t_windup` 与 `A_landing` 写入 LDF。

### 12.2 三类位移

| 类型 | 来源 |
|---|---|
| 冲量位移 | 内核积分 |
| 根运动位移 | 动画 montage |
| 外部事件位移 | TeleportEvent |

## 13. 动画接口

### 13.1 四类感知量

| # | 感知量 | 用途 |
|---|---|---|
| 1 | 逐脚接触标志 | 接触门控 |
| 2 | 逐脚地面平面 | 台阶/斜坡/脚部贴合 |
| 3 | 着力点世界坐标 | 位移一致性校验 |
| 4 | 质心投影 | 失稳判定 |

### 13.2 耦合模式

| 档位 | 位移权威 | 姿态来源 |
|---|---|---|
| Coupled | 动画根运动优先 | 动画 |
| Blended | 代码 | 动画 + 修正层 |
| Decoupled | 代码 | 程序化 + 次级运动 |

### 13.3 双向契约

下行：`MomentumState` + 未来轨迹 + 支撑平面。
上行：`MotionReport`（脚相位、锚点、根运动差、质心、质量标记）。
上行量经量化快照与 1 tick 闩锁进入求解器。

### 13.4 根运动策略

根运动授予 montage；常驻 locomotion 使用代码位移权威。根运动用于距离曲线、接触标注、脚滑诊断与累计距离比。

### 13.5 Distance Matching

动画保留根运动；播放位置按距离对齐；位移权威留在求解层。

坡面上距离匹配的 `bodySpeed` 取**实际水平速度**，不取设定 `GaitSpeed`。沿坡目标低于平地步频时（静摩擦锥/重力前馈把身体压慢），动画必须同步放慢；否则腿按平地步频走、身体每 tick 只前进 `cosθ` 那么多，支撑脚在接触相里被拖着滑。

### 13.6 脚滑健康度

`ratio = 代码累计位移 / 动画距离累计推进`。阈值 ±5%，每秒比较一次。

### 13.7 频率对齐

位移 60 Hz，动画搜索 30 Hz，姿态求值 60 Hz。接触快照在 tick 边界采样。

## 14. 性能预算

### 14.1 指标

| 指标 | 内容 |
|---|---|
| A-1 | 每次移动 CPU 耗时 |
| A-2 | 碰撞查询与扫掠次数 |
| A-3 | 每 tick 分配与状态写入量 |
| A-4 | 接触探针次数与力加总耗时 |

### 14.2 位移层预算

| 路径 | 单角色预算 |
|---|---|
| 人形常见 | 0.07–0.15 ms |
| 复杂（滑铲/攀爬/多足） | 0.15–0.35 ms |
| 巨兽（接触 QP） | 0.12–0.25 ms |

同屏分级：P0 1–4 个、P1 8–24、P2 32–128、P3 128+。预算数字以本文为唯一来源。

## 15. 数据

### 15.1 状态与权威

`CanonicalState`（48 B）、`AuthorityGrant`、`StepInput` / `StepResult`。

### 15.2 接触与牵引

`ContactBudget`、`SupportContext`、`ContactWrench`、`ContactLedger`。

### 15.3 配置

`ImpulseProfile`、`TurnConstraint`、`MediumResponse`、`LocomotionPattern`、`SupportPolicy`。

### 15.4 LDF

编辑格式 JSON；烘焙块由 `WriteLdfDocument` / `ReadLdfDocument` 处理；版本策略见 [Docs/LdfSchema.md](Docs/LdfSchema.md)。

## 16. 模块分解

### 16.1 模块边界

内核模块与依赖见 [Docs/KernelArchitecture.md](Docs/KernelArchitecture.md)。

### 16.2 目录

`Cbl/Core` 分组：`Contacts`、`Coupling`、`Data`、`Locomotion`、`Physics`、`Replay`、`Time`。平级：`Cbl/Math`、`Cbl/Ecs`、`Cbl/Abi`。

### 16.3 依赖

`Cbl/` 编译闭包包含 CNL 与 xxHash。动画运行时与 Bridge 位于 `Cbl/` 之外。

### 16.4 公开 API

C++ 宿主包含 `Cbl/Cbl.h`。C ABI 消费者包含 `Cbl/Abi/CblAbi.h`。

### 16.5 ECS 契约

交付 `ComponentContract.h`、`SystemContract.h` 与一致性套件。详见 [Docs/EcsContract.md](Docs/EcsContract.md)。

### 16.6 实现侧语义

实现细节由测试与 `static_assert` 冻结；语义条目见对应模块头文件与 [Docs/Testing.md](Docs/Testing.md)。

## 17. 阶段

| 阶段 | 内容 |
|---|---|
| M0 | 内核、纯内核测试台、搜索器攻击 |
| M1 | 宿主接入、A-1–A-4 |
| M2 | 四类感知量、脚滑 CI |
| M3 | 六足/多肢体切片 |
| M4 | LDF schema 与烘焙工具 |

后续阶段见 [Docs/Roadmap.md](Docs/Roadmap.md)。

## 18. 验收

| # | 判据 |
|---|---|
| S1 | 三类角色共享一份数据格式 |
| S2 | 连跳三档与提交率一致 |
| S3 | 脚滑比由内核位移计算 |
| S4 | 推腿转向为涌现 |
| S5 | 账本检测注入速度增益 |
| S6 | 搜索器攻击通过 |
| S7 | 多形状预算达标 |
| S8 | 回放与回滚逐位一致 |
| S9 | 1 tick 闩锁 |
| S10 | 形态中立通道集 |
| S11 | 台阶/坡面支撑分类 |
| S12 | 接触预算守恒 |
| S13 | 形态中立验收 |
| S14 | 摩擦角翻转 |
| S15 | 法向载荷含 cosθ |
| S16 | 接触点非空 |
| S17 | 坡面站/滑判据 |
| S18 | 异质法线接触满足力平衡、力矩平衡与摩擦锥（Stage A 静力 QP；全局速度级 LCP/角动量另列） |
| S19 | C ≥ 4 接触满足静力互补条件与固定迭代顺序（速度级全局互补另列） |
| S20 | 坡面沿坡恒速驱动：水平进度 = v·cosθ；单步切向损失 = g·sinθ·dt，法向投影无切向增益 |
| S21 | 上坡请求 ≤ μ_s·ΣN_k/m；粘着分支 slip = 0；32° 走路水平进度 ≥ 0.90·flat·cosθ，下坡 ≤ 1.30·flat |
| S22 | 台阶：W_lift = m·g·Δh 入账；单 tick 抬升 ≤ 一级；上下行全程接地 |

验收证据见 [Docs/Testing.md](Docs/Testing.md)；S18/S19 的当前实现边界与残余风险见 [math-verification.md](Docs/Research/math-verification.md)；S20–S22 的实测见 [grounding-and-slopes.md](Docs/Research/grounding-and-slopes.md)。

## 附录 A：默认参数

| 参数 | 默认 |
|---|---|
| 物理率 | 60 Hz |
| 提交率 | 60 tps |
| `MaxStepHeight` | 0.3 m |
| `MaxSlopeCosRaw` | cos 45° |
| 接触层 skin | 6 mm |
| 包含层 skin | 6 mm |
| 重锁周期 | 60 tick |
| 接触迟滞 | 2 帧 |
| 脚滑阈值 | ±5% |
