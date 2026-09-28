# CBL 架构与实现规范

> **适用范围**：CBL 内核（`Cbl/`）的架构、数据契约、算法、时序、预算与验收标准；与引擎无关，执行平台覆盖 UE5 / Unity / 自研。
> **权威性**：规范性——本仓库唯一的规范文档。其余文档只做解释、记录或汇总，与本文冲突时以本文为准。
> **状态**：M0 内核已通过退出门槛验收（§18）；M1–M4 的边界与未决项见 [Docs/Roadmap.md](Docs/Roadmap.md)。
> **核对基准**：以工作树为准。
> **相关文档**：文档入口 [Docs/00-index.md](Docs/00-index.md)、术语 [Docs/Glossary.md](Docs/Glossary.md)、实现留痕 [Docs/ImplementationNotes.md](Docs/ImplementationNotes.md)。
> **维护约定**：规范只写「必须怎样」；实现在规范沉默处的选择写进 ImplementationNotes，尚未定稿的写进 Roadmap，实测度量只写在 [Docs/Testing.md](Docs/Testing.md)；预算与阈值仍是本文条款。

**CBL** = Contact-Based Locomotion（基于接触的移动）；**LDF** = Locomotion Description Format（移动描述格式）。

## 本章导航

以下为两级索引：`§x` 为章，`§x.y` 为节。按标题文本检索即可，本索引不使用自动生成的锚点。

**第一部分 · 架构**

- §1 核心命题
- §2 三层流水线：§2.1 模块边界、§2.2 数据流、§2.3 架构决策
- §3 命名契约
- §4 单帧执行顺序
- §5 客户端一致性：§5.1 假设、§5.2 验收、§5.3 范围外项

**第二部分 · 核心规格**

- §6 动量内核：§6.1 冲量积分、§6.2 状态表示、§6.3 转向约束、§6.4 空中转向、§6.5 朝向转向
- §7 能量预算：§7.1 投影式预算、§7.2 量化参数、§7.3 积分器精度、§7.4 守恒账本、§7.5 搜索器攻击测试
- §8 `ImpulseProfile`：统一构造：§8.1 字段规格、§8.2 蓄力操作、§8.3 地面加速、§8.4 `holdMode` 三种蓄力曲线族、§8.5 设计换算公式
- §9 接触、发力与牵引：§9.1 三层职责、§9.2 `SubBody` 规格、§9.3 包含层离散化、§9.4 接触预算 `ContactBudget`、§9.5 接触驱动型与无接触型、§9.6 地形牵引混合 `TractionBlend` α、§9.7 逐脚地面判定、§9.8 攀爬锚点、§9.9 力旋量加总与分配、§9.10 `LocomotionPattern`、§9.11 涌现式转向与角动量、§9.12 平衡约束、§9.13 设计数据入口、§9.14 姿态稳定契约
- §10 状态权威与仲裁：§10.1 四层状态、§10.2 解析语义、§10.3 四条规则、§10.4 测试、§10.5 移动技能清单、§10.6 设计意图参数
- §11 输入系统：§11.1 五段流水线、§11.2 设备归一化、§11.3 参照系、§11.4 空中与地面意图一致、§11.5 实现清单、§11.6 预输入与宽容窗口、§11.7 输入快照、§11.8 数字输入的动画前置要求
- §12 移动前后摇时间轴：§12.1 连跳配方、§12.2 三类位移

**第三部分 · 动画接口与性能预算**

- §13 动画接口：§13.1 四类感知量、§13.2 耦合模式、§13.3 双向契约、§13.4 根运动策略、§13.5 Distance Matching 桥接、§13.6 脚滑健康度指标、§13.7 频率对齐
- §14 性能预算：§14.1 四个独立指标、§14.2 位移层预算

**第四部分 · 数据契约与实现**

- §15 补充数据结构：§15.1 状态与权威、§15.2 接触与牵引、§15.3 配置数据、§15.4 LDF 移动描述格式
- §16 模块分解：§16.1 模块边界、§16.2 目录结构、§16.3 依赖规则、§16.4 内核公开 API、§16.5 ECS 接入契约、§16.6 实现侧补充与留痕

**第五部分 · 交付与验收**

- §17 阶段划分
- §18 验收标准
- 附录 A · 设计参数默认值

实现中固化、规范尚未写清的语义：见 [Docs/ImplementationNotes.md](Docs/ImplementationNotes.md)；待办与待补条款：见 [Docs/Roadmap.md](Docs/Roadmap.md)。

---

# 第一部分 · 架构

## 1. 核心命题

移动模型采用「状态 → 意图 → 冲量 → 接触门控 → 积分」。

位移权（Authority）是显式对象，具备授予、回收、叠加三项操作。每帧的线动量归属、角动量归属、发力权、预算归属，从 `AuthorityGrant` 读取。

## 2. 三层流水线

```
输入 → 意图 → 权威
      Input / IntentResolver
          ↓ MotionIntent
状态权威 StateAuthority
          状态层仲裁, 输出 AuthorityGrant
          ↓ AuthorityGrant
冲量求解 ImpulseSolver
          冲量 → 接触门控 → 预算 → 积分 → collide-and-slide
          ↓ MomentumState + ContactSet
动画接口 AnimationCoupling
          接收四类感知量, 回吐 AnimGaitState (延迟 1 tick)
```

### 2.1 模块边界

| 模块 | 职责 | 公开接口 |
|---|---|---|
| `InputCapture` | 采样、去噪、时间戳、设备归一化 | `NormalizedInput Poll(dt)` |
| `IntentResolver` | 归并、量化、参照系变换、缓冲 | `MotionIntent Resolve(NormalizedInput, FramePolicy, Buffer)` |
| `StateAuthority` | 状态层、仲裁、权限授予 | `AuthorityGrant[] Arbitrate(MotionIntent, StateSet)` |
| `ImpulseSolver` | 冲量、门控、预算、积分、扫掠 | `MomentumState Step(MomentumState, AuthorityGrant[], CollisionSnapshot)` |
| `ContactSystem` | 探针、去抖、Snapshot、力加总 | `ContactSet Probe(...)` / `ContactWrench Sum(...)` |
| `AnimationCoupling` | 接收感知量、产出 `AnimGaitState` | `AnimGaitState Evaluate(MomentumState, Trajectory)` |
| `DataLayer` | 加载 `LDF` 移动描述包：Profile / 曲线 / 材质表 / `LocomotionPattern` | 只读查询 |
| `ConsistencyTest` | 录制回放、仲裁顺序测试、内核测试 | 测试驱动入口 |

### 2.2 数据流

模块间的数据传递顺序见 §4 单帧执行顺序。跨模块边界的数据项：

| 边界 | 数据项 |
|---|---|
| 意图 → 权威 | `MotionIntent`（每 tick 一个不可变快照） |
| 权威 → 求解 | `AuthorityGrant` |
| 求解 → 动画 | `MomentumState` + `ContactSet` + 未来轨迹 |
| 动画 → 求解 | `CollisionSnapshot`（延迟 1 tick） |
| 动画 → 权威 | `AnimGaitState`（延迟 1 tick） |

跨模块直接读取在 code review 阶段拦截。

### 2.3 架构决策

| # | 决策 |
|---|---|
| D1 | 位移求解器采用运动学 collide-and-slide，速度模型采用冲量模型 |
| D2 | 接触层与包含层分离：接触层负责地面判定与发力，包含层负责阻挡 |
| D3 | 包含层按状态离散化：`ContainmentProxy` 为按状态选定的固定形状组 |
| D4 | 动画回馈过量化快照，延迟 1 帧 |
| D5 | 意图每 tick 计算；门控作用于权威 |
| D6 | 多接触力旋量加总为可选模块，默认关闭 |

## 3. 命名契约

| 类别 | 标识符 | 含义 |
|---|---|---|
| 状态 | `MomentumState` | `{ p, speed, dir, m, yawRate }`，唯一位移状态源；实现类型为 `Physics::CanonicalState` |
| 状态 | `AngularAuthority` | `None \| YawOnly \| Full` |
| 意图 | `MotionIntent` | `{ desiredDir, desiredSpeed, targetTrajectory, charge, flags, priority, timestamp, source }` |
| 意图源 | `MotionIntentSource` | `Player \| AI \| Scripted \| Network` |
| 输入 | `NormalizedInput` | `{ move2D, lookDelta, charge, buttons, modality, chargeSource }` |
| 输入 | `IntentBufferEntry`, `GraceWindow` | 时间戳条目 + 单次消费标记 |
| 输入 | `FramePolicy` | `CameraRelative \| CharacterRelative \| SurfaceRelative \| Frozen(frameYaw)` |
| 输入 | `InputGateMask` | `(state × phase) → Accept \| Buffer \| Discard` |
| 输入 | `InputSnapshot` | 每 tick 不可变量化输入 |
| 权威 | `AuthorityGrant` | 线 / 角动量所有权、门控、预算、时间轴、优先级、累积模式 |
| 权威 | `AuthorityGrantProfile` | `Player \| AI \| Boss` |
| 状态层 | `MovementMode` | `Ground \| Air \| Swim \| Climb \| ZeroG \| Ragdoll \| Scripted`（同时唯一） |
| 状态层 | `LayeredAct` | 并存，带 `priority` / `accumulateMode` / `actId` |
| 状态层 | `AccumulateMode` | `Override \| Additive \| Set \| Ignore` |
| 接触 | `SubBody` | `{ bone, localShape, role, contactKind, thrustDir, gate, F_max }` |
| 接触 | `ContainmentProxy` | 按状态选定的固定形状组（≤4 凸体，相对根固定） |
| 接触 | `ContactInfo`, `ContactChannel` | 单次接触结果；离线烘焙接触曲线 |
| 接触 | `ContactBudget` | 各接触点的法向力分配与可用牵引预算 |
| 接触 | `CollisionSnapshot` | 每移动 tick 一次的量化快照 |
| 发力 | `ThrustPoint`, `ThrustPointSet` | 发力点 / 发力点集合 |
| 发力 | `TractionBlend` α | 地形牵引混合系数，仅接触驱动型运动使用 |
| 运动 | `LocomotionPattern` | 运动模式数据表：步态、发力映射、门控、平衡、角动量、姿态自由度 |
| 介质 | `MediumResponse` | 介质参数表：密度、阻力、升力、摩擦、排开体积、切换窗口 |
| 约束 | `TurnConstraint`, `ImpulseProfile`, `LocomotionTimeline` | 转向约束 / 冲量档 / 前后摇时间轴 |
| 平衡 | `BalanceConstraint` | `None \| SupportPolygon \| CapturePoint` |
| 动画 | `AnimGaitState`, `GaitCouplingMode` | 动画回馈包；`Coupled \| Blended \| Decoupled` |
| 位移 | `ForcedMomentum`, `TeleportEvent` | 强制动量；位置置位事件 |

## 4. 单帧执行顺序

```
1. 采集 → NormalizedInput              (高采样率或事件驱动)
2. 归并 + 量化 → MotionIntent           (每移动 tick 一个不可变快照)
3. 读取 CollisionSnapshot               (上一 tick 的快照)
4. 仲裁 → AuthorityGrant                (按 priority 降序, actId 升序 单次遍历)
5. 冲量求解
   5.1 计算 J_medium  (重力 + 浮力 + 介质阻力)
   5.2 计算 J_forced  (逐条 ForcedMomentum)
   5.3 计算接触预算 ContactBudget
   5.4 计算 J_int = Σ J_k  (逐接触点, 受执行器上限 + 摩擦锥)
   5.5 能量预算投影 (ΔE ≤ P·dt)
   5.6 积分 (逐项精确分解：① 瞬时冲量 ② 持续加速度 ③ 隐式阻尼；位移用梯形)
   5.7 collide-and-slide 位移
   5.8 应用 TeleportEvent (置位 + 终点校验 + 重钳制)
   5.9 角动量更新 (AngularAuthority != None)
   5.10 量化回写 MomentumState + 周期重锁
6. 写 CollisionSnapshot
7. 动画求值 → AnimGaitState             (下一 tick 生效)
```

## 5. 客户端一致性

### 5.1 假设

| # | 假设 |
|---|---|
| A1 | `Step()` 是纯函数：`(State, Grant, Snapshot, Config, dt) → State` |
| A2 | 固定步长，`dt` 为常量 |
| A3 | 固定迭代顺序，tie-break 使用 `actId` |
| A4 | 输入归并成每 tick 一个不可变快照 |
| A5 | 求解器只读 `CollisionSnapshot` |

核心层同时提供浮点实现与定点实现；定点化作为可选层。

### 5.2 验收

| # | 判据 |
|---|---|
| D1 | `Step()` 无全局状态读写（静态检查：无单例与全局可变状态） |
| D2 | 同一输入序列重复 N 次产出相同状态序列 |
| D3 | 渲染帧率与画质设置变化时位移结果保持相同 |
| D4 | 仲裁结果与 system 注册顺序无关 |
| D5 | `Cbl/` 可在无引擎环境编译并跑完全部内核测试 |

### 5.3 范围外项

| 范围外项 | 承担层 |
|---|---|
| 跨编译器与跨平台的逐 bit 一致 | 定点内核层 |
| 网络同步与回滚重放 | 网络层 |
| 跨机器结果一致 | 定点内核层 |

---

# 第二部分 · 核心规格

## 6. 动量内核

### 6.1 冲量积分

$$\mathbf{v}_1 = \mathbf{v}_0 + (\mathbf{J}_{int} + \mathbf{J}_{forced})/m,\qquad
\mathbf{v}_2 = \frac{\mathbf{v}_1 + \mathbf{a}_{medium}\,dt}{1 + k_{medium}\,dt},\qquad
\mathbf{p} \leftarrow \mathbf{p} + \tfrac{1}{2}\bigl(\mathbf{v}_1 + \mathbf{v}_2\bigr)dt + \mathbf{p}_{teleport}$$

其中 $\mathbf{J}_{int},\mathbf{J}_{forced}$ 是**瞬时冲量**（$\Delta\mathbf{v} = \mathbf{J}/m$，**不乘 $dt$**）、
$\mathbf{a}_{medium}$ 是**持续加速度**（重力、浮力等与速度无关项）、$k_{medium}$ 是**线性阻尼率**。
三者的离散原式不同：瞬时冲量贡献整步位移 $\Delta\mathbf{v}\,dt$，持续加速度贡献 $\tfrac12\mathbf{a}\,dt^2$，
阻尼用隐式因子 $1/(1+k\,dt)$ 保证无条件稳定。**必须分开**：把重力也并进 $\mathbf{J}$ 并整步用
$\mathbf{p} \leftarrow \mathbf{p} + \mathbf{v}\,dt$，会引入 $\tfrac12\mathbf{a}\,dt^2$ 的一阶误差
（正比于 $dt$，即随物理更新率变化）。

| 项 | 来源 | 受预算限制 | 账本归属 |
|---|---|---|---|
| $\mathbf{J}_{int}$ | 角色发力：`ImpulseProfile` / `ThrustPointSet` | 受 $P_{character}$ / $P_{air}$ | 角色做功 |
| $\mathbf{J}_{medium}$ | 介质：重力 + 浮力 + 阻力 | 不受限 | 耗散项 / 外力项 |
| $\mathbf{J}_{forced}$ | 技能、脚本、网络下发、外部爆炸、击飞 | 不受角色预算限制 | 独立账本 |

**每 tick 取一项阻力**，由当前 `MovementMode` 选定的介质模型给出：

| `MovementMode` | 介质模型 | 升力 / 浮力项 | 阻尼项 | 摩擦 |
|---|---|---|---|---|
| `Ground` | 地面接触模型 | — | $\mu N$ | 采用 |
| `Air` | 空气模型 | 升力 | 空气阻力 | 不采用 |
| `Swim` | 液体模型 | 浮力 $\rho_{液体}V$ | 该液体阻力 | 不采用 |
| `ZeroG` | 真空模型 | — | $\mathbf{R} = 0$ | 不采用 |
| `Climb` | 锚点约束模型 | — | 锚点约束 | 不采用 |

```
MediumResponse {
  medium      : Ground | Air | Liquid(water | lava | oil) | Vacuum
  rho         : 密度
  Cd          : 阻力系数
  Cl          : 升力系数
  muStatic    : 静摩擦系数
  muKinetic   : 动摩擦系数
  displacedV  : 排开体积 V
  transition  : 介质切换宽限窗口
}
```

$$\mathbf{R}_{Ground} = -\mu N\,\hat{\mathbf{t}},\qquad
\mathbf{R}_{Air} = -\tfrac{1}{2}\rho C_d A|\mathbf{v}|\mathbf{v} - \tfrac{1}{2}\rho C_l A|\mathbf{v}|\mathbf{v}\times\hat{\mathbf{u}}_{lift}$$

$$\mathbf{B} = -\rho_{介质}\,V_{浸没}\,\mathbf{g}$$

静 / 动摩擦分离（`Ground` 介质）：

```
if |v_t| < v_eps and |F_applied_t| <= mu_s * N:
    a_t = 0
else:
    a_t = -mu_k * N * v̂_t / m
```

**数值稳定性**：速度**必须**用隐式因子 $1/(1+k\,dt)$（无条件稳定），位置**必须**用梯形（velocity Verlet）
$\mathbf{p} \leftarrow \mathbf{p} + \tfrac{1}{2}(\mathbf{v}_1+\mathbf{v}_2)\,dt$（见上式）。恒定加速度下该形式解析精确，
因此自由落体与跳跃弧线**不得**随物理更新率变化。历史口径与修订记录见 [Docs/ImplementationNotes.md](Docs/ImplementationNotes.md) §14.2。

$$v \leftarrow \frac{v}{1 + k\,dt}$$

**介质切换**：按宽限窗口后的判定结果切换；升力与阻力置于同一介质模型内。

### 6.2 状态表示

```
MomentumState {
  p       : fixed-point vec3        // 位置
  speed   : fixed-point scalar      // 速率标量, 量子 q
  dir     : quantized unit vector   // 方向, 每 tick 重归一化
  m       : scalar                  // 质量
  yawRate : fixed-point scalar      // 角速度
}
// v = speed * dir
```

速率与方向分开存储。

### 6.3 转向约束

$$a_{forward,max} = a_{forward,design}(v)\cdot m_{表面}\cdot m_{状态}$$

$$a_{lat,max}(v) = a_{lat,design}(v)\cdot m_{表面}\cdot m_{状态} + a_{pivot}e^{-v/v_{pivot}}$$

$$\omega_{max}(v) = \mathrm{clamp}\!\left(\frac{a_{lat,max}(v)}{\max(|v|, v_{eps})},\; 0,\; \omega_{cap}\right)$$

**转向参数表**（$a_{forward}$ / $a_{lat}$ 单位 m/s²，$m_{推进}$ / $m_{横移}$ 为无量纲乘子；到满速与 90° 转向按 v=6 m/s、写实默认档计）：

| 类别 | 档位 / 材质 | 推进（$a_{forward}$ 或 $m_{推进}$） | 横移（$a_{lat}$ 或 $m_{横移}$） | 落地吸收附加 | 到满速（v=6） | 90° 转向 |
|---|---|---|---|---|---|---|
| 档位 | 写实开放世界（沙地） | 6.0 | 4.0 | — | 1.000 s | 2.356 s |
| 档位 | 写实开放世界（玻璃） | 6.0 | 1.2 | — | 1.000 s | 7.854 s |
| 档位 | 写实默认 | 8.8 | 8.8 | — | 0.682 s | 1.071 s |
| 档位 | 主流第三人称 | 20 | 20 | — | 0.300 s | 0.471 s |
| 档位 | 竞技 | 57 | 57 | — | 0.105 s | 0.165 s |
| 档位 | 坦克 / Boss | 4.0 | 1.5 | — | 1.500 s | 6.283 s |
| 材质 | 混凝土 / 沥青 | 1.00 | 1.00 | 0.00 | 0.682 s | 1.071 s |
| 材质 | 湿滑草地 | 0.70 | 0.55 | 0.10 | 0.974 s | 1.947 s |
| 材质 | 沙地 | 0.45 | 0.40 | 0.35 | 1.515 s | 2.677 s |
| 材质 | 冰面 | 0.12 | 0.10 | 0.00 | 5.682 s | 10.710 s |
| 材质 | 泥沼 | 0.30 | 0.25 | 0.60 | 2.273 s | 4.284 s |

**写实档转向量级与三档对照**（$a_{pivot}$=20 m/s²、$v_{pivot}$=1.5 m/s、$\omega_{cap}$=30 rad/s、$a_{lat,design}$=8.8；写实档含枢转项，竞技档恒定 40 m/s²，幻想档瞬时）：

| v (m/s) | $a_{lat,max}$ | $\omega_{max}$ | 写实 90° 耗时 | 竞技 90° 耗时 | 幻想 90° 耗时 |
|---|---|---|---|---|---|
| 0.5 | 23.16 | 30.00 rad/s (1719°/s) | 0.052 s（3 帧） | — | 0.052 s |
| 1.0 | 19.10 | 19.10 rad/s (1094°/s) | 0.082 s（4.9 帧） | 0.079 s | 0.052 s |
| 1.5 | 16.19 | 10.79 rad/s (618°/s) | 0.146 s | — | 0.052 s |
| 3.0 | 11.54 | 3.85 rad/s (220°/s) | 0.409 s（24.5 帧） | 0.118 s | 0.052 s |
| 6.0 | 9.20 | 1.53 rad/s (88°/s) | 1.025 s（61.5 帧） | 0.236 s | 0.052 s |
| 12.0 | 8.84 | 0.74 rad/s (42°/s) | 2.133 s（128 帧） | 0.471 s | 0.052 s |
### 6.4 空中转向

| 档位 | 行为 | $\Delta E$ | 授权来源 |
|---|---|---|---|
| `Physical` | 速度矢量保持，身体朝向可变 | 0 | 默认 |
| `Redirect` | 速度矢量绕竖直轴旋转，模长保持不变 | 0 | 技能授予 |
| `Thrust` | 模长可变，受 $P_{air}$ 上限与燃料约束 | $P_{air}\,dt$ | 技能授予 |

`Redirect` 档闭式解：$\mathbf{J} = -\alpha\mathbf{v} + \beta\hat{\mathbf{n}}$，其中 $\alpha = m\,d\theta^2/2$、$\beta = m|\mathbf{v}|d\theta$。

**$P_{air}$ 档位表**（m=80 kg，|v|=6 m/s，dt=1/60）：

| $P_{air}$ | 每秒加速能力 | 空中转向角速度 | 90° 耗时 |
|---|---|---|---|
| 0 W | 0.0000 m/s | 0 °/s（`Redirect` 档可转） | — |
| 50 W | 0.1042 m/s | 82.7 °/s | 1.088 s |
| 200 W | 0.4164 m/s | 165.4 °/s | 0.544 s |
| 520 W | 1.0817 m/s | 266.7 °/s | 0.360 s |
| 2000 W | 4.1428 m/s | 523.0 °/s | 0.172 s |

### 6.5 朝向转向

$$\omega_{yaw} \le \omega_{yaw,curve}(|v|)$$

| 输入设备 / 角色 | $\omega_{yaw}$ |
|---|---|
| 硬核 FPS 键鼠 | $\infty$ |
| 手柄 | 由 $\omega_{yaw,curve}$ 限制 |
| 第三人称写实 | 随速度递减 |
| 巨型 Boss | 取小值 |

位移转向与朝向转向为两个独立通道。

## 7. 能量预算

### 7.1 投影式预算

$$\Delta E = \mathbf{J}\cdot\mathbf{v} + \frac{|\mathbf{J}|^2}{2m} \le P_{budget}\,dt$$

超预算时按标量 $\alpha$ 缩放 $\mathbf{J}' = \alpha\mathbf{J}$：

$$\alpha = \frac{-\mathbf{J}\cdot\mathbf{v} + \sqrt{(\mathbf{J}\cdot\mathbf{v})^2 + \frac{4|\mathbf{J}|^2}{2m}P_{budget}dt}}{2\cdot\frac{|\mathbf{J}|^2}{2m}}$$

```
if J·v < 0 and 0.5*m*(v)^2 >= P_budget*dt:
    alpha = 0
alpha = clamp(alpha, 0, 1)
```

每步从当前状态重算 $\Delta E$。

### 7.2 量化参数

| 速率量子 $q$ | 最坏全偏置 10 秒 | 占 6 m/s 比例 | 无偏随机游走 10 秒（$\sigma = q\sqrt{N/12}$，$N = 600$） |
|---|---|---|---|
| 1/1024 | 0.586 m/s | 9.77% | 6.90e-3 |
| 1/4096 | 0.146 m/s | 2.44% | 1.73e-3 |
| 1/65536（默认） | 0.0092 m/s | 0.153% | 1.08e-4 |

> **$\sigma$ 只用于尺度估计，不作为界**：有界性验收看「最坏全偏置」列与残差回灌，不用 $\sigma$。历史口径与修订记录见 [Docs/ImplementationNotes.md](Docs/ImplementationNotes.md)。

| 项 | 配置 |
|---|---|
| 舍入方式 | 舍入到最近 |
| 重锁周期 | 每 60 tick 向下重锁 |
| $v_{max}$ | 硬钳制，作为裁剪器使用 |

### 7.3 积分器精度

位置积分采用**逐项精确分解**（见 §16.6）：两类力解析精确，误差只剩量化与"事件时刻"。

| 项 | 数值（10 s，任意物理率 40–240 Hz） |
|---|---|
| 持续加速度（重力） | **解析精确**：490.5000 m（浮点 0 量子差异；定点 ≤ 1 量子） |
| 步首瞬时冲量 | **离散精确**：$\Delta p = (J/m)\,dt$，无 $\tfrac12\Delta v\,dt$ 残余 |
| 线性阻尼 | 二阶、无条件稳定（$k\,dt = 10^3$ 不发散） |
| 事件时刻（步内 τ 按因果约定落在步首） | **≤ $\|\Delta v\|\,dt$**（唯一与更新率有关的项） |
| 量化 | 位置 ≤ $q_p/2 = 1.22\times10^{-4}$ m，速度 ≤ $q_v/2 = 7.6\times10^{-6}$ m/s |

> 历史口径与修订记录见 [Docs/ImplementationNotes.md](Docs/ImplementationNotes.md) §14.2。

### 7.4 守恒账本

$$E \le E_0 + \int P_{character}\,dt + \Sigma W_{ext} + \varepsilon$$

| 账目 | 内容 | 频率 |
|---|---|---|
| `P_character` | 角色主动发力，受预算限制 | 每 tick |
| `R_medium` | 介质阻力，耗散项 | 每 tick |
| `J_forced` | 强制动量：技能、脚本、外部爆炸、击飞 | 事件 / 每 tick |

### 7.5 搜索器攻击测试

```
find argmax_{输入序列} ( speed(t_end) − speed(t_0) )
约束: 无外部冲量、无合法发力源
assert max_gain < ε        // ε = 1e-3 m/s over 60 s
```

新增技能与状态进入主分支前通过该测试。

## 8. `ImpulseProfile`：统一构造

### 8.1 字段规格

```
ImpulseProfile {
  id
  gate      : { contact: ContactKind[] | always, phase: PhaseMask }
  shape     : Curve[0..1] over normalized t
  F_max     : N
  t_max     : s                                // 蓄满所需时长；0 = 恒满蓄力
  t_min     : s
  holdMode  : Instant | Ramp | Latch
  v_target  : m/s | null
  release   : Keep | Cut(factor) | Decay
  cooldown  : s
  budget    : shared(P_air) | own(P) | v_max_only
}
```

### 8.2 蓄力操作

按住 = 蓄能，松开 = 释放。冲量在释放时刻一次性施加。

```
charge(t) = clamp01( t_hold / t_max )
J_release = charge(t_hold) · J_max
// 触发事件: 松开, 或 t_hold >= t_max
// 蓄能期间: 不施加 J, 位移按介质模型演化
```

| 参数 | 含义 | 默认值 | 可调范围 |
|---|---|---|---|
| $t_{max}$ | 蓄满所需时长 | 0.10–0.20 s | $[0, \infty)$ |
| $t_{min}$ | 触发所需最短按住 | 0 | $[0, t_{max}]$ |
| $J_{max}$ | 满蓄力冲量 | 由目标高度反算 | — |
| `release` | 释放后的速度处理 | `Keep` | `Keep \| Cut \| Decay` |

**$t_{max}$ 档位**：0 = 恒满蓄力，按下即最大跳跃；0.1 s = 点按即满蓄力（默认档）；0.2 s = 极短按略低，正常按即满；0.5–1.0 s = 需在原地按住才有最大高度；$\to \infty$ = 按住越久跳越高。

**蓄力适用行为**（蓄能通道 → 释放内容）：

- 跳跃：跳跃键 → 竖直冲量。
- 冲刺 / 突进：冲刺键 → 水平冲量。
- 蓄力扑击 / 突刺：攻击键 → 前向冲量。
- 攀爬跃起：跳跃键（挂边时）→ 由锚点法线定向的冲量。
- 游泳分水 / 蹬壁：动作键 → 沿当前朝向的液体推力。
- 蓄力翻滚 / 弹射起步：移动键 → 摩擦系数临时覆盖 + 冲量。

**换算式**（m=80 kg）：

$$\mathbf{J}_{z} = \int_0^{t_{hold}}\mathbf{F}(\tau)\,d\tau, \qquad v_z = \frac{|\mathbf{J}_z|}{m}, \qquad t_{hold} \le t_{max}$$

| 目标高度 | $v_0 = \sqrt{2gh}$ | 到顶时间 | 需要冲量 $J_{max}$ |
|---|---|---|---|
| 0.5 m | 3.132 m/s | 0.319 s | 250.6 kg·m/s |
| 1.0 m | 4.429 m/s | 0.452 s | 354.4 kg·m/s |
| 2.0 m | 6.264 m/s | 0.639 s | 501.1 kg·m/s |
| 3.0 m | 7.672 m/s | 0.782 s | 613.8 kg·m/s |

**实现要求（蓄力）**：

1. 蓄能期间位移**必须**按介质模型演化。
2. 释放事件**应**每 tick 触发一次，由 §11.7 的缓冲门控保证不丢。
3. $t_{max} = 0$ 时按下即满蓄力并立即释放。
4. `charge` 由本地计算。

**三个时间常数**：$t_{attain}$（`ImpulseProfile` 力曲线）为达到目标速度所需时长；$t_{max}$（`ImpulseProfile` 蓄力窗口）为蓄满所需时长；$t_{windup}$（`LocomotionTimeline`）为发力起始时刻。

### 8.3 地面加速

$$\mathbf{F}(\mathbf{v}) = \mathrm{clamp}\!\Big(F_{max},\; \frac{m\,(\mathbf{v}_{target}-\mathbf{v})}{dt}\Big)$$

### 8.4 `holdMode` 三种蓄力曲线族

| `holdMode` | 蓄力曲线 | 点按（约 100 ms）结果 | 典型用途 |
|---|---|---|---|
| `Instant` | 单 tick 施加完整 $J$ | 满效果 | 街机跳跃、传送类技能 |
| `Ramp` | $\Delta v \propto$ 按住时长 | 由 $t_{max}$ 决定 | 键鼠推进、写实加速 |
| `Latch` | 达阈值即锁定到 `v_target` | 点按即锁定 | 蓄力扑击 |

`Ramp` 的点按强度由 $t_{max}$ 决定：$t_{max}=0.1$ s 得 100% 满蓄力，$t_{max}=0.5$ s 得 20%，$t_{max}=\infty$ 得 0%。
按住 17 / 50 / 167 / 333 ms 时 $\Delta v$ = 0.125 / 0.375 / 1.25 / 2.50 m/s（$F_{max}$=600 N，m=80 kg，`holdMode: Ramp`）。
摩擦衰减（$\mu=0.9$）：松手 0.1 s 损失 0.883 m/s（$\mu=0.3$ 时 0.294 m/s）。

### 8.5 设计换算公式

$$F_{max} \approx \frac{m\,v_{target}}{t_{attain}}$$

| 目标到达时间 | $F_{max}$（m=80, v=6） | 等效加速度 |
|---|---|---|
| 0.10 s | 4800 N | 6.12 g |
| 0.30 s | 1600 N | 2.04 g |
| 0.68 s | 706 N | 0.90 g |
| 1.00 s | 480 N | 0.61 g |

---

## 9. 接触、发力与牵引

### 9.1 三层职责

| 层 | 职责 | 机制 |
|---|---|---|
| 接触层 `ContactSensor` + `ThrustPoint` | 多接触判定、逐点发力、力加总 | 球 / 射线查询 |
| 包含层 `ContainmentProxy` | 阻挡、去穿透 | 扫掠 + 递归滑动 |
| 接触通道 `ContactChannel` | 动画侧接触相位 | 离线烘焙曲线 |

### 9.2 `SubBody` 规格

```
SubBody {
  bone        : bone ref
  localShape  : Sphere | Capsule | Box | ConvexHull
  role        : Containment | ContactProbe | Both
  contactKind : FootToe | FootHeel | Hand | Knee | Hip | Tail | Anchor | Water | Wall
  thrustDir   : local vec3
  F_max       : N
  gate        : GateMask
}
```

### 9.3 包含层离散化

| 肢体运动速度 | 30 Hz 单帧位移 | 60 Hz 单帧位移 |
|---|---|---|
| 1 m/s | 3.3 cm | 1.7 cm |
| 2 m/s | 6.7 cm | 3.3 cm |
| 4 m/s | 13.3 cm | 6.7 cm |
| 8 m/s | 26.7 cm | 13.3 cm |

碰撞半径 0.34 m 时 `skin width` = 3.4 cm（半径的 10%）。

```
ContainmentProxy = 按状态选定的固定形状组
   { stand: 3, crouch: 2, slide: 2, climb: 3, swim: 2 }   // 每套 ≤4 凸体, 相对根固定
   由 MovementMode / LayeredAct 切换
```

### 9.4 接触预算 `ContactBudget`

```
ContactBudget {
  perPoint   : { k, point, normal, mu, N_k, gateOpen }
  count      : 参与发力的接触点数
  N_total    : Σ N_k
  F_traction : Σ ( mu_k * N_k )        // 可用牵引预算
  model      : StaticallyDeterminate | LoadShare
}
```

**法向力分配**：

| 模型 | 适用 `LocomotionPattern` | 分配公式 |
|---|---|---|
| `StaticallyDeterminate` | 六足、四足、蛇形 | $N_k = m g$（每点承担全重） |
| `LoadShare` | 人形两足、飞行、水生 | $N_k = m g / C$ |
| 攀爬 / 挂边 | 由锚点求解 | 由锚点反力给出 |

**牵引消耗源**（即 §9.6 中 $B_{actual}$ 的构成）：

- 主动加速：$F_{acc} = m \cdot a_{requested}$。
- 顺坡重力分量：$F_{slope} = m g \sin\theta$。
- 转向侧向力：$F_{lat} = m \cdot a_{lat}$。
- 介质阻力：$\mathbf{R}_{medium}$。

### 9.5 接触驱动型与无接触型

**牵引预算只存在于接触驱动型运动。**

| 类型 | 典型 `LocomotionPattern` | 推进来源 | 牵引预算 | 参数 `α` |
|---|---|---|---|---|
| **接触驱动型** | 人形行走、人形攀爬、六足、四足、蛇形 | 地面接触的摩擦反力 | 有，受地形制约 | **采用** |
| **无接触型** | 飞行、悬停、水生、掘进、`ZeroG` | 介质反作用力（翼 / 鳍 / 推进器） | 无 | **不采用** |

**无接触型的速度由力与功率直接给出**：

$$v_{phys} = \sqrt{\frac{F_{max}}{\tfrac12\rho C_d A}},\qquad v_{actual} = \min(v_{phys},\ v_{target})$$

| 场景 | $F_{max}$ | $v_{phys}$ | $v_{target}$ | $v_{actual}$ |
|---|---|---|---|---|
| 人类 · 空气 | 800 N | 43.20 m/s | 5 m/s | 5.00 m/s |
| 人类 · 水 | 800 N | 1.51 m/s | 5 m/s | 1.51 m/s |
| 鱼 · 水 | 20 N | 1.41 m/s | 5 m/s | 1.41 m/s |
| 蜘蛛 · 水 | 200 N | 2.83 m/s | 5 m/s | 2.83 m/s |

飞行与游泳没有多接触点牵引竞争，速度与设计值的差异直接由介质阻力给出。

### 9.6 地形牵引混合 `TractionBlend` α

**α 混合的是牵引预算，作用在驱动力上。** 它解决多接触点运动在不同地形上的牵引差异。

```
B_design = mu_pattern · m · g                        // 模式声明的设计牵引
B_actual = Σ ( mu_k · N_k )                          // 当前地形的地面反力预算
B_eff    = B_actual + α · ( B_design − B_actual )
λ(α)     = B_eff / B_actual                          // 执行器放大倍数
a_eff    = B_eff / m
v(t)     = min( v_target, a_eff · t )                // 达到目标速度前的演化
```

**$\alpha$ 的语义**：$\alpha = 0$ 为完全物理（牵引预算等于当前地形的地面反力，速度完全由地形与接触条件决定）；$\alpha = 1$ 为完全设计（牵引预算等于模式声明的设计值，速度按设计曲线演化，与地形差异无关）；$0 < \alpha < 1$ 为混合，地形影响按比例保留。

$$\lambda(\alpha) = \frac{1}{1 - \alpha\,(1 - B_{actual}/B_{design})}$$

**采用 $\alpha$ 的形态（演示参数，按项目标定）**：

| 形态 | 介质 | $\mu_{pattern}$ | $\mu_{actual}$ | 到满速 α=0 | α=0.5 | α=1 |
|---|---|---|---|---|---|---|
| 人形 80 kg · 沥青 | 地面 | 0.90 | 0.90 | 0.57 s | 0.57 s | 0.57 s |
| 人形 80 kg · 湿草地 | 地面 | 0.70 | 0.55 | 0.93 s | 0.82 s | 0.73 s |
| 人形 80 kg · 沙地 | 地面 | 0.45 | 0.40 | 1.27 s | 1.20 s | 1.13 s |
| 人形 80 kg · 冰面 | 地面 | 0.12 | 0.12 | 4.25 s | 4.25 s | 4.25 s |
| 六足 600 kg · 好地形 | 地面 | 0.80 | 0.75 | 0.68 s | 0.66 s | 0.64 s |
| 六足 600 kg · 泥沼 | 地面 | 0.80 | 0.30 | 1.70 s | 0.93 s | 0.64 s |

**配置项**：与 §9.10 的 `LocomotionPattern` 字段一致——`α` 与 `mu_pattern` 仅接触驱动型配置；`v_target`、`F_max` / `P_max`、`ρ` / `Cd` / `A` 为全部类型配置。

**加载期校验（`LocomotionPattern` 与牵引）**：

| # | 牵引校验项 | 失败处理 |
|---|---|---|
| 1 | 接触驱动型配置了 `α` 与 `mu_pattern` | 加载失败 |
| 2 | 无接触型未配置 `α` | 加载失败 |
| 3 | 各 `ThrustPoint` 的 `F_max` 为正值 | 加载失败 |
| 4 | `B_eff` 与 `F_max` 的差值 | 记录偏差，供参数调整 |

### 9.7 逐脚地面判定

```
for F in {L, R}:
    hit_F = sweepDown(from: bone_foot_F, len: stepDown + proxyBottomOffset)
    if hit_F:
        groundZ_F = hit_F.point.z; normal_F = hit_F.normal; material_F = hit_F.material
    contact_F = debounce(hit_F, nFrames = 2, hysteresis = 2 cm)

Δh = max(groundZ_F for F if contact_F) − proxyBottomZ
if Δh > 0 and Δh <= stepMax and slopeOK(normal_F)
   and sweep(proxy, up = Δh, forward = v*dt) is clear:
        proxy.z += Δh
else if contact_L and contact_R:
        footTarget_L = groundZ_L; footTarget_R = groundZ_R

tilt = clamp(angleBetween(normal_L, normal_R), 0, tiltMax)
proxy.up = slerp(proxy.up, averageNormal, tiltRate * dt)
```

### 9.8 攀爬锚点

| 场景 | 方案 |
|---|---|
| 不平整地面 / 台阶 / 斜坡 | 逐脚探针 + IK |
| 攀爬 / 翻越 / 挂边 | 作者化锚点 `ContactKind.Anchor` |

锚点由关卡设计放置，带迟滞窗口。

### 9.9 力旋量加总与分配

$$\mathbf{J}_{int} = \sum_{k} \mathbf{J}_k, \qquad \boldsymbol{\tau}_{int} = \sum_k \big(\mathbf{r}_k \times \mathbf{J}_k\big)$$

每个 $\mathbf{J}_k$ 受两个约束：

1. 执行器上限：$|\mathbf{J}_k| \le F_{max,k}\,dt$
2. 该接触点的摩擦锥：$\mathbf{J}_k$ 落在 $\mathbf{n}_k$ 定义的锥内

| 接触数 C | 方法 | 成本 |
|---|---|---|
| C ≤ 3 | 直接加总 + 逐点锥投影（贪心，O(C)） | < 0.005 ms |
| C ≥ 4 | 接触 QP（二次规划，Quadratic Programming；最小二乘 + 锥约束） | 0.05–0.20 ms；20 Hz 下采样后 0.017–0.067 ms |

**分派顺序**：

```
// 1) 由设计曲线算出期望运动
a_desired = TurnConstraint.aForward/aLat(v) · m_surface · m_state
a_desired = ProjectOntoIntent(a_desired, MotionIntent)
// 2) 计算牵引预算
B_eff = B_actual + α · (B_design − B_actual)
// 3) 在预算内分派到各发力点
J_k = Distribute(a_desired · m, thrustPoints, frictionCones, B_eff)
// 4) 可行性裁剪作用于总量
J_total = Σ J_k
if |J_total| < |a_desired · m · dt|:
    J_total = 沿意图方向缩放
```

**四条硬约束**：

| # | 约束 | 数学形式 |
|---|---|---|
| ① | 意图方向守恒 | $\mathbf{J}_{int}\cdot\hat{\mathbf{d}}_{desired} \ge 0$，夹角 $\le \theta_{max}$ |
| ② | 偏航方向由意图或设计约束给出 | $\mathrm{sign}(\tau_{int}) = \mathrm{sign}(\tau_{desired})$ |
| ③ | 单点方向对齐合力意图 | $\mathbf{J}_k \cdot \hat{\mathbf{d}}_{desired} \ge 0$ |
| ④ | 结果落在设计包络内 | $\mathbf{J}_{int} \in \mathrm{Envelope}(a_{forward},\ a_{lat},\ m_{surface},\ m_{state})$ |

**受设计包络约束的来源**：

| 来源 | 受约束 |
|---|---|
| 内部发力 $\mathbf{J}_{int}$ | 是 |
| 外部冲量 $\mathbf{J}_{forced}$ | 否，作为事件改变轨迹 |
| 介质项 $\mathbf{J}_{medium}$ | 不适用 |

### 9.10 `LocomotionPattern`

```
LocomotionPattern {
  id          : PatternId
  kind        : ContactDriven | NonContact
  gait        : PhaseSequence
  thrustMap   : Map<Intent, {points, dir}>
  contactKind : Medium
  gate        : GateMask
  balance     : BalanceConstraint
  angular     : AngularAuthority
  posture     : PostureFreedom

  // 接触驱动型
  alpha       : scalar          // 0..1  地形牵引混合
  mu_pattern  : scalar          // 模式设计牵引系数

  // 全部类型
  v_target    : scalar          // 设计速度上限
  F_max       : scalar          // 能力上限
  P_max       : scalar          // 功率上限
  rho, Cd, A  : scalar          // 介质与体型参数
}
```

**运动模式配置表**：

| `LocomotionPattern` | 类型 | 发力点 | 接触目标 | 门控 | 平衡 | 角动量 |
|---|---|---|---|---|---|---|
| 人形行走 | 接触驱动 | 双脚（交替） | 地面 | 着地 | `None` | `None` |
| 人形攀爬 | 接触驱动 | 双手 + 双脚 | 锚点 / 地面 | 锚点已抓握 | `SupportPolygon` | `YawOnly` |
| 六足 | 接触驱动 | 六足（三角步态） | 地面 | ≥3 足着地 | `SupportPolygon` | `Full` |
| 四足 | 接触驱动 | 四足（对角小跑） | 地面 | ≥2 足着地 | `SupportPolygon` | `YawOnly` |
| 蛇形 | 接触驱动 | 全身接触段 | 地面 | 任一接触段着地 | `SupportPolygon` | `Full` |
| 飞行 | 无接触 | 翼 / 推进器 | 空气 | `always` | `None` | `Full` |
| 悬停 | 无接触 | 翼 / 喷口 | 空气 | `always` | `None` | `Full` |
| 水生 | 无接触 | 鳍 / 尾 / 四肢 | 液体 | `always` | `None` | `Full` |
| 掘进 | 无接触 | 头 / 前肢 | 前方介质 | 介质存在 | `None` | `Full` |

**分派方向由 `LocomotionPattern` 显式给出**：

| 生物 | 前进意图分派 | 转向分派 |
|---|---|---|
| 人形两足 | 交替单足推进 | 位移转向曲线 $\omega_{max}(v)$ |
| 六足 | 三角步态成组推进 | 左右组推力差 |
| 蛇形 | 接触段相位推进 | 身体弯曲（角动量或锚点） |
| 飞行 | 翼 / 推进器定向 | 翼差动或独立通道 |
| 水生 | 鳍尾定相位 | 尾摆方向 |

**分层职责**：

| 层 | 与形态相关 | 与形态无关 |
|---|---|---|
| 输入 | — | 摇杆 / 按键 / 蓄力 / 缓冲 |
| 意图 | — | `MotionIntent` |
| 权威 | `LocomotionPattern` 选定 | 仲裁四条规则 / 预算 / 门控语义 |
| 求解 | `ThrustPointSet` + `LocomotionPattern` | 冲量积分 / 介质阻力 / 能量预算 / collide-and-slide |
| 动画 | 骨架与动画数据 | 感知量接口 / 双向契约 / 脚滑指标 |

**实现要求**：

| # | 要求 |
|---|---|
| 1 | 新增可操控生物 = 新增一条 `LocomotionPattern` + 一个 `ThrustPointSet` |
| 2 | 同一骨架可挂多个 `LocomotionPattern` |
| 3 | 移动求解层不出现物种名 |
| 4 | 玩家操控生物与 NPC 生物共用同一份配置 |

**权威边界**：

```
动画     → 提供感知量              (§9.13)
求解器   → 在设计包络内分派        (§9.9)
外部事件 → 改变轨迹                (§12.2)
```

### 9.11 涌现式转向与角动量

| 场景 | 计算 | 结果 |
|---|---|---|
| 六足（600 kg，足半径 1.2 m），左 3 足各 800 N 向前，右 3 足不发力 | $\tau = 3\times800\times1.2 = 2880$ N·m；$I=600$ kg·m² | $\alpha = 4.8$ rad/s²，1 秒后 275°/s |

单足推力上限由牵引预算分配得出。转向力矩与牵引预算一并校验。

| 配置 | 典型适用 | 成本 |
|---|---|---|
| `AngularAuthority: None` | 人形（独立朝向通道） | 最低 |
| `AngularAuthority: YawOnly` | 人形带手感微调 | 中 |
| `AngularAuthority: Full` | 六足 / 龙 / 多肢体 | 高 |

### 9.12 平衡约束

```
BalanceConstraint: None | SupportPolygon | CapturePoint
```

| 配置 | 典型适用 |
|---|---|
| `None` | 人形、飞行、水生 |
| `SupportPolygon` | 多足（接触点凸包，力心位于包内） |
| `CapturePoint` | 高速奔跑的多足与动态平衡者 |

### 9.13 设计数据入口

**内环与外环**：

| 环 | 频率 | 内容 | 权威 |
|---|---|---|---|
| 内环 | 位移 tick（60 Hz） | 冲量 → 门控 → 预算 → 积分 | 唯一位移来源 |
| 外环 | 动画 tick（30 Hz） | 姿态求值 | 视觉修正 |

外环在每帧结束时将根偏移与骨盆偏移归零。

**上行量白名单**：

| 上行量 | 类型 | 用途 |
|---|---|---|
| `contactFlags` | 布尔 | 接触门控 |
| `groundPlaneL/R` | 平面 | 逐脚地面 / 台阶 |
| `plantedPoint` | 位置 | 与位移做一致性校验 |
| `balanceProjection` | 位置 | 失稳判定 |

```
① 上行量字段限于位置 / 方向 / 布尔
② 动画层对 MomentumState 无写权限（编译期不可见）
③ 运动学量由动画求值后重新计算
```

**加载期校验（能力与包络）**：

| # | 能力校验项 | 失败处理 |
|---|---|---|
| 1 | $\sum_k F_{max,k} \ge m\,a_{target}$ | 加载失败，输出差额 N 值 |
| 2 | 所需合力矩 $\le$ 牵引预算 × 有效力臂 | 加载失败 |
| 3 | 单点推力 $\le$ 该点摩擦锥上限 | 警告并要求确认 |
| 4 | $m > 0$、$C \ge 1$、单位向量已归一化 | 加载失败 |
| 5 | 转向曲线取值区间覆盖 $a_{target}$ | 警告 |

校验失败按报错处理，进入配置修正流程。

**反馈路径**：

```
Solve(内环) → 位移状态 (tick N)
             ↓ 同步接口 (含相位 / 接触相位 / 未来轨迹)
Evaluate(外环) → 姿态 (tick N)
             ↓ 修正层 (腿IK / 脚锁定 / 步幅 / 朝向变形)
提交最终姿态
```

外环向内环提交下一 tick 生效的授权请求。

### 9.14 姿态稳定契约

```
L3 输出: ContactWrench (合力 + 合力矩)
L4 收敛: 姿态误差 e_pose = 动画目标姿态 − 物理姿态
回馈通道: AnimGaitState.balanceProjection / plantedPoint 差异
e_pose 持续超阈值 → L2 降低该角色的 BalanceConstraint 或切薄耦合档
```

---

## 10. 状态权威与仲裁

### 10.1 四层状态

| 层 | 语义 | 并发 |
|---|---|---|
| `MovementMode` | `Ground / Air / Swim / Climb / ZeroG / Ragdoll / Scripted` | 同时唯一 |
| `LayeredAct` | Slide / WallRun / Dash / Knockback / RootMotion / Grapple / Ladder / PathFollow / Jetpack | 并存，四种累积模式 + 优先级 |
| `AbilityState` | 攻击 / 技能 / 受击 | Tag 门控 |
| `StateTransition` | 全局或绑定到某模式 | — |

### 10.2 解析语义

解析语义为一组显式规则，回答多 act 同时生效时的四个问题：

| 问题 | 规则内容 |
|---|---|
| 求解顺序 | 决定击飞与冲刺的叠加关系 |
| 合成模式 | 决定钩爪与冲刺的速度归属 |
| 预算归属 | 决定合计功率是否越界 |
| 取消时的动量继承 | 决定角色在 act 结束时的速度 |

**测试场景**：冲刺 + 爆炸击飞 + 钩爪牵引 + 喷气背包同时生效。

### 10.3 四条规则

| # | 仲裁规则 |
|---|---|
| ① | 按 `(priority 降序, actId 升序)` 排序，单次遍历，置于一个显式有序的 system 内 |
| ② | `Override / Additive / Set / Ignore` 四种模式，每个 act 显式声明，缺失时编译报错 |
| ③ | 地面使用 $v_{max}$ + 设计曲线；空中所有角色内 act 共享同一个 $P_{air}$；外部力走独立账本 |
| ④ | 高优先级 act 取消低优先级的发力授权，速度由物理演化 |

### 10.4 测试

| 测试 | 内容 |
|---|---|
| act 时序 | act 起止 tick 的精确性 |
| 仲裁可复现性 | 多 act 重叠时结果与 system 顺序无关（§5.2 D4） |

### 10.5 移动技能清单

| 技能类型 | 技能映射 |
|---|---|
| 滑铲 | `postureModifier` + 摩擦系数覆盖 + 方向约束 + 更换 `ContainmentProxy` |
| 冲刺（Dash） | `ImpulseProfile{ holdMode: Instant, t_max: 1 tick, cooldown }`，走 $\mathbf{J}_{int}$ |
| 闪现 / 传送 | 直接置位 $\mathbf{p}_{teleport}$，速度策略显式声明 |
| 强制位移 | 走 $\mathbf{J}_{forced}$，`ignore` 门控，独立账本 |
| 喷气背包 | `ImpulseProfile{ gate: always, holdMode: Ramp, t_max: ∞, budget: own(P_air), fuel }` |
| 加速 buff | 修改 $P_{max}$ 与 $F_{max}$ 的乘数 |
| 钩爪 | `LayeredAct` + 绳长约束 + `gate: ContactKind.Anchor` |
| 击飞 | 外部冲量通道，`gate: ignore`，受 $v_{max}$ 限制 |
| 持续击飞 | 外力场作为 $\mathbf{J}_{forced}$ 的连续形式，独立账本 |

### 10.6 设计意图参数

| 参数 | 作用 |
|---|---|
| $A_{landing}$ | 落地吸收率 |
| $t_{windup}$ | 前摇时长 |
| $P_{air}$ | 空中功率预算 |

技巧强度通过上述数值连续调整。

---

## 11. 输入系统

### 11.1 五段流水线

```
L0 采集   设备原始轴 + 时间戳；非移动状态仍采样
L1 映射   物理按键 → 动作(Action) → 意图(Intent)
L2 意图化 MoveIntent2D / 参照系变换 / 蓄力 / IntentBuffer
L3 门控   InputGateMask per (state × phase): Accept | Buffer | Discard
L4 打包   每 tick 量化成一个不可变快照
```

### 11.2 设备归一化

| | 键鼠 | 手柄 |
|---|---|---|
| 移动量 | WASD 离散 8 向，模长 0/1 | 左摇杆连续，模长 = 推杆量 |
| 视角 | 鼠标为增量设备（`yaw += sens·dx`） | 右摇杆为速率设备（`yaw += rate·deflection·dt`） |
| 力度 | 由按住时长提供 | 由推杆量提供 |

键鼠通过 `ImpulseProfile.holdMode = Ramp` 与 $t_{max}$ 获得模拟速度控制。手柄额外配置 `chargeSource: Deflection`。

### 11.3 参照系

```
FramePolicy  (per MovementMode)
  CameraRelative     | 地面 / 空中 / 游泳
  CharacterRelative  | 锁敌 strafe
  SurfaceRelative    | 攀爬
  Frozen(frameYaw)   | 零重力 / 无重力载具
```

### 11.4 空中与地面意图一致

规则：意图每 tick 计算，门控作用于权威。

| 手段 | 配置 |
|---|---|
| `SteeringAuthority` | 权重曲线，落地后 0→1 ramp，约 0.1 s |
| 动画表达 | 空中扭身、收腿、展臂 |
| 技能授予 | 翅膀 / 喷气 / 虚空步 → 授予 `SteeringAuthority` |

**决策项**：键鼠玩家空中 A/D 的反馈形态，配置为仅动画反馈，或配置为极小空中 `SteeringAuthority`（默认关闭）。

### 11.5 实现清单

| # | 项 | 配置 |
|---|---|---|
| ① | 死区 | 采用 Radial（径向） |
| ② | 输入幅值 | `if (|input| > 1) input /= |input|;` 后参与积分 |
| ③ | 相机相对变换 | 投影到水平面 |

### 11.6 预输入与宽容窗口

```
IntentBufferEntry { action, timestamp, priority, consumed, canExpire }
```

| 项 | 值 |
|---|---|
| 通用缓冲窗口 | 150–200 ms（9–12 帧 @60fps） |
| 跳跃缓冲 | 0.08–0.18 s |
| 土狼时间 | 0.05–0.2 s |
| 去重 | 同动作 50 ms 内合并 |
| 消费 | 窗口开启时消费最旧匹配条目，单次消费 |
| 优先级 | `HIGH > NORMAL > LOW`，同优先级按时间戳 |

**门控三态**：`Accept` / `Buffer` / `Discard`。

| 规则 | 内容 |
|---|---|
| R1 | 前摇期间的动作一律 `Buffer` |
| R2 | `Buffer` 条目在窗口开启的当 tick 执行 |
| R3 | 消费顺序：最旧优先；跳跃与核心移动动作优先于次要动作 |
| R4 | 每条目单次消费，消费后失效 |
| R5 | 缓冲窗口期间保留转向与视角控制 |

### 11.7 输入快照

```
InputSnapshot {
  moveX   : int8
  moveY   : int8
  lookYaw : int16
  charge  : uint8
  buttons : uint16
}
```

| # | 快照规则 |
|---|---|
| 1 | 输入采样率与移动提交率解耦；采样归并成每 tick 一个快照 |
| 2 | 量化在归并时完成 |
| 3 | 快照生成后保持不变，供回放读取 |

网络报文布局与回滚协调由网络层承担。

### 11.8 数字输入的动画前置要求

键鼠的 `desiredDir` 为 8 个方向。宿主动画数据库覆盖 8 向，或由姿态变形吸收缺口。

---

## 12. 移动前后摇时间轴

$$\text{Anticipation}(t_{windup}) \to \text{Impulse}(t_{impulse}) \to \text{Sustain}(t_{sustain}) \to \text{Recovery}(t_{recovery})$$

`Impulse` 与 `Sustain` 相位施加 $\mathbf{J}_{int}$；前摇与后摇期间位移按介质模型演化。

### 12.1 连跳配方

$$v_{out} = \underbrace{(v_{in} - \mu_{eff}\,g\,t_{windup})}_{地面摩擦衰减}\cdot\underbrace{(1 - A_{landing})}_{落地吸收},\qquad \mu_{eff} \le \mu$$

| 符号 | 含义 | 取值 |
|---|---|---|
| $A_{landing}$ | 落地吸收率 | 按档位设定 |
| $t_{windup}$ | 落地后到冲量相位的时长 | $\ge 0$ |
| $\mu_{eff}$ | 有效地面摩擦系数 | 默认 6.18 m/s² 对应系数 |
| $P_{air}$ | 空中功率预算 | 作用于 `Impulse` / `Sustain` 相位与空中微操 |

**三档配方**：

| 设计目标 | $A_{landing}$ | $t_{windup}$ | 保留速度 | 保留率 |
|---|---|---|---|---|
| 无连跳 | 0.8 | 100 ms | 1.076 m/s | 17.9% |
| 有限连跳 | 0.3 | 50 ms | 3.984 m/s | 66.4% |
| 经典连跳 | 0.0 | 16.7 ms（1 帧） | 5.897 m/s | 98.3% |

**完整矩阵**：

| $A_{landing}$ | 1 帧 (16.7 ms) | 50 ms | 100 ms | 150 ms |
|---|---|---|---|---|
| 0.0 | 5.897 m/s (98.3%) | 5.691 (94.8%) | 5.382 (89.7%) | 5.073 (84.5%) |
| 0.3 | 4.128 (68.8%) | 3.984 (66.4%) | 3.767 (62.8%) | 3.551 (59.2%) |
| 0.8 | 1.179 (19.7%) | 1.138 (19.0%) | 1.076 (17.9%) | 1.015 (16.9%) |

$$\frac{\partial v_{out}}{\partial t_{windup}} = -\mu_{eff}\,g\,(1 - A_{landing})$$

| $A_{landing}$ | 灵敏度 | 100 ms 前摇的速率代价 |
|---|---|---|
| 0.0 | $-8.83$ m/s² | 0.883 m/s |
| 0.3 | $-6.18$ m/s² | 0.618 m/s |
| 0.8 | $-1.77$ m/s² | 0.177 m/s |

**调参顺序**：先定 $A_{landing}$，再定前摇。

**标定项**：$A_{landing}$ 与 $\mu_{eff}$ 通过反演标定确定：给定 $v_{in}$、$t_{windup}$、$A_{landing}$，实测 $v_{out}$。标定完成前，上表作为设计区间使用。

| # | 前摇设计检查项 |
|---|---|
| ① | 前摇期间玩家可转向、可观察、可持续输入 |
| ② | 落地后的跳跃输入进入缓冲（§11.6 R1/R2） |
| ③ | 提供 $t_{windup} = 0$ 的连续退化路径 |
| ④ | 前摇期间动画呈现可读的蓄势动作 |

| # | 实现要求（前后摇） |
|---|---|
| 1 | $t_{windup}$ 与 $P_{air}$ 同属一个 `LocomotionTimeline`，由同一计数器驱动 |
| 2 | `Anticipation` 相位不施加 $\mathbf{J}_{int}$；`Impulse` / `Sustain` 相位施加 |
| 3 | 三档由 $(A_{landing},\ t_{windup},\ P_{air})$ 连续取值产生 |

### 12.2 三类位移

| # | 来源 | 公式位置 | 典型技能 | 受预算限制 | 受 $v_{max}$ 钳制 | 账本 |
|---|---|---|---|---|---|---|
| ① | 正常积分 | $\mathbf{p} + \mathbf{v}\,dt$ | 走 / 跑 / 跳 / 落地 | 是 | 是 | 角色做功 |
| ② | 强制冲量 | $\mathbf{J}_{forced}$ | 冲刺、喷气背包、击飞、爆炸、钩爪反作用力 | 否 | 是 | 独立账本 |
| ③ | 直接置位 | $\mathbf{p}_{teleport}$ | 闪现、传送、过场脚本、复活 | 否 | 不适用 | 独立登记 |

**闪现的三项语义**：

| # | 语义 | 取值 |
|---|---|---|
| 1 | 速度策略 | `Keep` 或 `Reset(0)`，显式声明 |
| 2 | 终点合法性 | 检查 `ContainmentProxy` 在终点是否穿透；不合法时退回发射点 |
| 3 | 与碰撞的交互 | 忽略中间几何；`Anchor` 类阻挡参与判定 |

**账本登记与一致性**：

```
Ledger.record(TeleportEvent { tick, from, to, speedPolicy, cause })
ClampSpeed(state, vMax); RelockDown(state);
```

| 要求 | 说明 |
|---|---|
| 置位事件进入输入 / 事件流 | 回放时位置一致 |
| `TeleportEvent` 登记 | 见上方 `Ledger.record` |
| 置位后重钳制 | `ClampSpeed` + `RelockDown` |

---

# 第三部分 · 动画接口与性能预算

## 13. 动画接口

### 13.1 四类感知量

CBL 对动画层的全部要求：

| # | 感知量 | 用途 |
|---|---|---|
| 1 | 逐脚接触标志 | 接触门控 |
| 2 | 逐脚地面平面 | 台阶 / 斜坡 / 脚部贴合 |
| 3 | 着力点世界坐标 | 与位移做一致性校验 |
| 4 | 质心投影 | 失稳判定（多足平衡约束） |

四类量影响下一 tick，并经过 `CollisionSnapshot` 量化快照（§9.13、§15.2）。

姿态来源由宿主选定：状态机、混合空间、Motion Matching、程序化方案。

### 13.2 耦合模式

| 档位 | 位移权威 | 姿态来源 |
|---|---|---|
| `Coupled` | 动画（根运动优先） | 动画 |
| `Blended`（默认） | 代码（冲量求解） | 动画 + 宿主修正层 |
| `Decoupled` | 代码 | 程序化 + 次级运动 |

耦合档由 `Anchor` 类接触或 montage 通过数据切换。

### 13.3 双向契约

```
下行（移动 → 动画）:
  MomentumState { position, v, speed, dir, yawRate, contacts, mode }
  + 未来轨迹

上行（动画 → 移动）:
  AnimGaitState {
    contactChannels,      // 离线标注的接触相位
    footPhase,            // 摆动 / 支撑
    plantedPoint,         // 着力点世界坐标
    rootBoneDelta,        // 根骨与代理偏差（>50° 触发原地转身）
    balanceProjection,    // 质心投影
    groundPlaneL/R,       // 逐脚地面平面
  }
  上行量经过 CollisionSnapshot 量化/快照后进入求解器
```

上行量的白名单见 §9.13。

### 13.4 根运动策略

根运动授予 montage（攻击 / 翻越 / 处决 / 攀爬），常驻 locomotion 使用代码位移权威。

**根运动的数据贡献**：

| # | 贡献 | 用途 |
|---|---|---|
| ① | 距离曲线的烘焙来源 | 起步 / 急停 / 落地的时序同步 |
| ② | 离线接触标注的坐标空间 | 脚尖世界速度（0.5–0.1 m/s）的判定 |
| ③ | 脚滑诊断的对比基准 | 运行时脚尖速度与源数据比对 |
| ④ | 累计距离比 | 即 §13.6 的脚滑健康度指标 |

**局部用途**：montage 位移（per-montage 根运动权威）与根骨偏移通道（吸收代码位移与动画位移的短期不一致，起步 / 轴转时 10–20 cm 偏差）。

**前置管线要求**：动画外包规范包含「保留根运动数据」条目。

### 13.5 Distance Matching 桥接

| 项 | 要求 |
|---|---|
| 数据前提 | 动画保留根运动（§13.4 ①） |
| 与求解层的关系 | 改变动画播放位置；位移权威保留在求解层 |

### 13.6 脚滑健康度指标

$$\text{健康度} = \frac{\text{代码累计位移}}{\text{动画距离曲线的累计推进}}$$

| 代码速度 | 动画曲线推进 | 比值 | 判定 |
|---|---|---|---|
| 6 m/s | 6 m/s | 1.000 | 正常 |
| 6 m/s | 5.5 m/s | 1.091 | 报警 |
| 5 m/s | 4 m/s | 1.250 | 报警 |
| 6 m/s | 3 m/s | 2.000 | 报警 |

阈值 ±5%，每秒比较一次。该指标纳入 CI。

### 13.7 频率对齐

位移 60 Hz、动画 30 Hz。接触快照在位移 tick 边界采样，动画 tick 之间复用 / 插值。

---

## 14. 性能预算

### 14.1 四个独立指标

| # | 指标 | 单位 | 测量覆盖要求 |
|---|---|---|---|
| A-1 | 每次移动 CPU 耗时 | ms / 次 / 角色 | 统计「每次移动」的实际调用次数（含物理步） |
| A-2 | 碰撞查询与扫掠次数 | 次 / 帧 / 角色 | 平地与复杂地形分别测量 |
| A-3 | 每 tick 分配与状态写入量 | B / tick / 角色 | 位移层与动画层分别统计 |
| A-4 | 接触探针次数 + 力加总耗时 | 次 + ms / 帧 | 常规路径与 slide / climb / 多足路径分别测量（后者为常规路径的 2–3 倍） |

**测量工具**：`Bench/`（配置 `-DCBL_BUILD_BENCH=ON`）给出单步成本、AoS（结构体数组，Array of Structs）批量吞吐（含等效带宽）、
多线程扩展性与「线程数不改变结果」的位一致性判定。测量方法与宿主侧预算见
[Docs/PerformanceBudget.md](Docs/PerformanceBudget.md)，实测数字见 [Docs/Testing.md](Docs/Testing.md)。

### 14.2 位移层预算

**宿主基线**：

| 宿主 | 每次移动耗时 | 相对变化 |
|---|---|---|
| PhysX（UE 4.27） | 0.065 ms | 基准 |
| Chaos（UE 4.27） | 0.09 ms | +29% |
| UE 5.4–5.5 | 0.10 ms | +35% |

**本系统增量**：

| 项 | 单角色成本 |
|---|---|
| 冲量、牵引预算与投影 | < 0.005 ms |
| 包容代理扫掠（1 主形状） | 0.05–0.10 ms |
| 额外扫掠形状（slide / climb 激活时） | +0.03–0.10 ms |
| 接触探针 ×4–8 | 0.008–0.040 ms |
| 力加总（贪心锥投影，O(C)） | < 0.005 ms |
| 力加总（接触 QP，C=6，20 Hz） | 0.017–0.067 ms |
| 状态仲裁 | < 0.003 ms |

**合计**：

| 路径 | 单角色成本 | 相对运动学基线（0.10 ms） |
|---|---|---|
| 人形常见路径 | 0.07–0.15 ms | +0% ~ +50% |
| 复杂路径（滑铲 / 攀爬 / 多足） | 0.15–0.35 ms | +50% ~ +250% |
| 巨兽（含接触 QP @20 Hz） | 0.12–0.25 ms | +20% ~ +150% |

**同屏角色分级**：

| 层级 | 数量 | 每角色预算 | 处理策略 |
|---|---|---|---|
| P0 玩家 / 近距重要 | 1–4 | ≤ 0.15 ms | 多形状扫掠 + 8 探针 + 仲裁 + 力加总 |
| P1 场内 NPC | 8–24 | ≤ 0.06 ms | 单形状扫掠 + 2 探针 + 单 act 仲裁 |
| P2 远距 | 32–128 | ≤ 0.02 ms | 缓存地面 + 简化扫掠 |
| P3 远景人群 | 128+ | ≈ 0 | 共享姿态 + 位置插值 |

**接触探针采样率**：

| 方案 | 成本 | 覆盖 |
|---|---|---|
| 60 Hz 探针 + 包围球预剔除 | 2× | 完整覆盖 1–2 帧的接触 |
| 30 Hz 探针 | 1× | 覆盖 1–2 帧的接触 |

采用 60 Hz 探针，并用离线 `ContactChannel` 做交叉校验。

**并行化**：位移求解按角色独立并行，满足固定迭代顺序、无共享状态、`CollisionSnapshot` 只读三项条件。

**已移出的内容**：动画层预算、内存与压缩预算、测量方法三节（Unreal 侧数据与工具链）已移出规范，见
[Docs/PerformanceBudget.md](Docs/PerformanceBudget.md)。§14.2 的 P0–P3 分级与位移层增量仍是
§17（M1）与 §18（S7）的验收依据。

---

# 第四部分 · 数据契约与实现

## 15. 补充数据结构

> 本章收录其余章节未展开的结构体定义。已定义的结构见：
> `MomentumState` §6.2 ；`MediumResponse` §6.1 ；`ImpulseProfile` §8.1 ；`SubBody` §9.2 ；`ContactBudget` §9.4 ；`LocomotionPattern` §9.10 ；`InputSnapshot` §11.7 ；`AnimGaitState` §13.3 。

### 15.1 状态与权威

```
MotionIntent {
  desiredDir      : vec3_fixed | null
  desiredSpeed    : scalar_fixed
  targetTrajectory: Trajectory | null   // −0.2s 历史 → +1.0s 预测
  charge          : uint8
  flags           : uint32
  priority        : int32
  timestamp       : uint32
  source          : MotionIntentSource
}

AuthorityGrant {
  linearOwner   : ActId | Player | AI | External
  angularOwner  : ActId | None
  gate          : ContactKind[]
  budgetP       : scalar
  vMax          : scalar
  timeline      : LocomotionTimeline | null
  priority      : int32
  accumulate    : AccumulateMode
  actId         : uint32
}

LocomotionTimeline { tWindup; tImpulse; tSustain; tRecovery }

ForcedMomentum { J : vec3; cause : Skill | Script | Network | Explosion | Knockback; tick : uint32 }

TeleportEvent  { tick; from : vec3; to : vec3; speedPolicy : Keep | Reset; cause : Skill | Script | Respawn }
```

### 15.2 接触与牵引

```
ContainmentProxy { shapes : ConvexShape[<=4]; key : ProxyKey }

ContactInfo {
  kind          : ContactKind
  point         : vec3_fixed
  normal        : unit_fixed
  material      : MaterialId
  normalImpulse : scalar
  frictionCone  : scalar      // tan(theta)
}

ContactWrench { J : vec3_fixed; T : vec3_fixed }

CollisionSnapshot { tick; contactFlags; groundPlaneL; groundPlaneR; anchorFlags }
```

### 15.3 配置数据

```
TurnConstraint {
  aForward(v) : Curve
  aLat(v)     : Curve
  aPivot      : scalar
  vPivot      : scalar
  omegaCap    : scalar
  airMode     : Physical | Redirect | Thrust
}
```

### 15.4 LDF 移动描述格式

**LDF 是 schema 与校验规则；JSON 是其编辑阶段的一种序列化语法。** LDF 描述"必须存在哪些字段、字段的类型、单位与取值范围"，不规定字节布局。

| 阶段 | 承载物 | 格式 |
|---|---|---|
| 编辑阶段 | LDF 源文件 | JSON（可读写、可 diff） |
| 烘焙阶段 | 各宿主运行时表 | 宿主原生资产（DataTable / ScriptableObject / 二进制块） |
| 运行阶段 | 加载后的只读表 | 宿主原生内存布局 |

> **运行时读取宿主原生资产。** LDF 是编辑与交换层，在烘焙期转换为宿主表。

**LDF 描述的数据模型**：

| 单元 | 定义位置 |
|---|---|
| `LocomotionPattern` | §9.10 |
| `ThrustPointSet` / `ThrustPoint` | §9.2、§15.3 |
| `MediumResponse` / `MaterialResponse` | §6.1、§15.3 |
| `TurnConstraint` | §15.3 |
| `ImpulseProfile` | §8.1 |
| `LocomotionTimeline` | §15.1 |
| `ContainmentProxy` | §9.3 |

**LDF 提供的四项保证**：

| # | 保证 | 内容 |
|---|---|---|
| 1 | 单位统一 | 全部物理量采用 SI：长度 m、时间 s、质量 kg、力 N、功率 W、角度 rad |
| 2 | 字段名固定 | 采用 §3 命名契约中的标识符拼写 |
| 3 | 显式声明 | 可选字段必须在源文件中显式声明；加载器按声明值读取 |
| 4 | 加载期校验 | §9.6、§9.13 的校验项在 LDF 加载时执行，失败按报错处理 |

**版本字段**：

```
LdfDocument {
  schemaVersion : uint16      // LDF schema 版本
  patterns      : LocomotionPattern[]
  thrustSets    : ThrustPointSet[]
  media         : MediumResponse[]
  materials     : MaterialResponse[]
  turns         : TurnConstraint[]
  profiles      : ImpulseProfile[]
}
```

**JSON 表达的约束**：

| # | 约束 |
|---|---|
| 1 | 曲线使用采样点数组或闭式参数表达，不用自由格式字符串 |
| 2 | 枚举值使用 §3 命名契约中的拼写 |
| 3 | 数值字段使用 SI 单位，字段名带单位后缀（如 `v_target_mps`、`t_windup_s`） |
| 4 | 浮点量在编辑阶段允许，烘焙阶段按 §7.2 的量子量化 |

**与 M4 阶段的关系**：M4 交付物为 LDF schema、序列化读写、烘焙工具与编辑工具（§17）。

## 16. 模块分解

### 16.1 模块边界

见 §2.1。

### 16.2 目录结构

**目标布局（M4 及以后的设想，不是当前路径，不得作为 `#include`、文件路径或目录引用依据）**：`data/`、`host/{unreal,unity,custom}`、`debug/` 当前尚未创建；当前布局以紧随其后的「已落地布局」为唯一权威。

```
CBL/
  Cbl/
    fixed/         // 定点向量、量化、查表三角
    state/         // MomentumState, 量化, 重锁
    authority/     // 状态层, 仲裁, 四条规则
    impulse/       // ImpulseProfile, 预算投影, 积分
    contact/       // 探针, 去抖, 接触预算, 力加总, QP
    constraint/    // TurnConstraint, MediumResponse, MaterialResponse
    locomotion/    // LocomotionPattern, TractionBlend, 分派
  data/
    schema/        // LDF 移动描述格式
    bake/          // 离线接触曲线烘焙
  host/
    unreal/
    unity/
    custom/
  debug/
    probe_view/    // 逐脚探针可视化
    replay/        // 录制回放
  Test/
```

**已落地布局（当前唯一权威版本）**：宿主适配器与 Demo 同树，由 `CBL_BUILD_KERNEL` 门控（见 §16.3）；`Core/` 是「移动本体」分组，`Math/`、`Ecs/`、`Abi/` 与它平级。

```
Cbl/              引擎无关内核；构建期包含根是仓库根，安装期是 <prefix>/include/
  Cbl.h           公开 API 总入口（伞形头）
  Core/           移动控制本体：认识「移动」这件事的模块
    Contacts/     接触契约、快照、探针请求、宿主坐标约定、
                  支撑帧、接触预算、冲量求解、对等耦合、
                  包含层 collide-and-slide
    Locomotion/   权威授权与四条仲裁规则、输入快照（InputSnapshot.h）
    Physics/      规范化状态与状态算子、工位层、介质、
                  能量预算、浮点与定点两条积分器
    Replay/       稳定哈希、状态哈希、回放帧
    Time/         提交率、物理率、闭式调度与时钟
  Math/           通用数值，不认识「移动」：量子表、量化、定点基本操作、标量别名
  Ecs/            ECS（实体-组件-系统）接入契约（组件编号与系统表）
  Abi/            稳定 C ABI（应用二进制接口）门面
Demo/             参考宿主 + 3D 测试场景（SDL3 + OpenGL 3.3 core）
  Host/Geometry/  参考几何适配器（CBL::HostGeometry），不参与安装
Test/             gtest 验收套件（套件清单与用例数见 Docs/Testing.md）
Bench/            微基准（CBL_BUILD_BENCH=ON）：单步成本、AoS 吞吐、多线程扩展性
CMake/ Scripts/ Tools/ Docs/ ThirdParty/   工程脚手架与第三方源码
```

命名空间：`Cbl::Kernel::{Math, Physics, Contacts, Locomotion, Replay, Ecs, Time, Abi}`，
宿主适配器为 `Cbl::Host::Geometry`。**`Core/` 只是目录上的分组，不是命名空间段**——
`Cbl/Core/Contacts/` 里的类型仍然叫 `Cbl::Kernel::Contacts`；`Core/` 之下是认识「移动」的模块，
`Math/`、`Ecs/`、`Abi/` 是与内核本体平级的通用件。头文件路径形如
`<Cbl/Core/Contacts/Solve.h>`。构建期的包含根是仓库根，安装期的包含根是 `<prefix>/include/`，
两期写的是同一行 `#include`；头与实现同目录，因此搬走一个模块只需要移动一个目录。
**模块目录是稳定契约，具体头文件名不是**：同一模块内的头文件允许拆分或合并。因此
**C++ 宿主只包含 `<Cbl/Cbl.h>`**（伞形总入口，转包含全部公开头；`Detail/` 等内部头不属于契约），
**C ABI 消费者只包含 `<Cbl/Abi/CblAbi.h>`**；业务代码不逐个包含模块头。

### 16.3 依赖规则

```
host   → data → core
debug  → core (只读)
test   → core (只读)
core   ✗→ host
core   ✗→ data 的运行时可变部分
```

`Cbl/` 在无引擎环境下编译，并跑完全部内核测试。模块**内部**的依赖方向与禁止反向的边，
由契约测试 `Test/Framework/KernelDependencyTest.cpp` 与静态检查共同守住，逐条列在
[Docs/KernelArchitecture.md](Docs/KernelArchitecture.md)。

### 16.4 内核公开 API

本节按实现状态列出内核公开入口；签名以头文件为准，命名空间为 `Cbl::Kernel::`。
C++ 宿主统一包含 `<Cbl/Cbl.h>`（伞形总入口，见 §16.2）；C ABI 消费者包含 `<Cbl/Abi/CblAbi.h>`。

| 入口 | 签名（简写） | 状态 |
|---|---|---|
| `Physics::Step` | `StepResult Step(const StepInput&)`（`<Cbl/Core/Physics/Integrator.h>`） | 已实现 |
| `Physics::StepAuthorized` | `StepResult StepAuthorized(const StepInput&)`，不做能量预算投影（§7.1） | 已实现 |
| `Physics::ProjectEnergy` | `ImpulseVector ProjectEnergy(const EnergyBudgetInput&)`（`EnergyBudget.h`，§7.1） | 已实现 |
| `Contacts::AggregateSupport` | `bool AggregateSupport(const ActorContacts& current, const ActorContacts& previous, const SupportPolicy&, SupportFrame&, const SupportContext& = {})` | 已实现 |
| `Contacts::BuildContactBudget` | `bool BuildContactBudget(const ContactBudgetInput&, ContactBudget&)`（§9.4、§4 步骤 5.3） | 已实现 |
| `Contacts::SolveContacts` | `ContactSolveResult SolveContacts(const ContactSolveInput&)`（§9.9） | 已实现 |
| `Contacts::StepWithContacts` | `Physics::StepResult StepWithContacts(const Physics::StepInput&, const ContactSolveInput&)` | 已实现 |
| `Contacts::ApplyTeleport` | `Physics::CanonicalState ApplyTeleport(const Physics::CanonicalState&, const TeleportEvent&)`（§4 步骤 5.8；终点结论由宿主给出） | 已实现 |
| `Locomotion::Arbitrate` | `AuthorityError Arbitrate(const AuthorityGrant* candidates, size_t count, AuthorityGrant* outSorted, size_t capacity, ArbitrationReport&)`（§10.3） | 已实现 |
| `Replay::HashState` | `uint64_t HashState(const Physics::CanonicalState&, uint64_t seed)` | 已实现 |
| `Replay::SerializeState` | `bool SerializeState(const Physics::CanonicalState&, uint8_t* out, size_t capacity)` | 已实现 |
| `Math` 量化与重锁 | `QuantizePosition`、`QuantizeSpeed`、`QuantizeDirectionAxis`、`RelockDownSpeed`、`RelockDownYawRate`（`Math/Quantization.h`） | 已实现 |
| `Time` 调度 | `TickClock`、`GetPhysicsStepsForTick`、`GetTotalPhysicsSteps`、`GetPhysicsDelta`（`Core/Time/`） | 已实现 |
| C ABI | `cbl_*` 共 16 个（`Cbl/Abi/CblAbi.h`，契约见 [Docs/CAbi.md](Docs/CAbi.md)） | 已实现 |

C ABI 的 16 个入口：`cbl_get_abi_version`、`cbl_check_abi_version`、`cbl_get_struct_size`、`cbl_snapshot_bytes`、`cbl_default_snapshot_bytes`、`cbl_step`、`cbl_step_authorized`、`cbl_step_with_contacts`、`cbl_solve_contacts`、`cbl_aggregate_support`、`cbl_arbitrate`、`cbl_arbitrate_ex`、`cbl_hash_state`、`cbl_hash_snapshot`、`cbl_reset_snapshot`、`cbl_push_actor_contact`。

`Step(StateIn, GrantIn, SnapshotIn, Config, dt)` 是目标形态，不是当前签名：当前 `Physics::Step` 只接收 `const StepInput&`（含状态、工位层、步长、冲量与介质），授权与接触快照分别由 `Locomotion::Arbitrate` 与 `Contacts::SolveContacts` / `Contacts::StepWithContacts` 承担。未实现的名字见 §16.6。

### 16.5 ECS 接入契约（由本仓库定义）

`Cbl/` 不实现 ECS：实体、原型、查询与调度由各宿主引擎独立实现。内核只交付三样东西：

- 组件契约表 `ComponentSchema`：编号、名字、字节大小、对齐、可平凡复制、标准布局、单位；
- 系统契约表 `SystemTable`：阶段（`Input` / `Intent` / `Authority` / `Impulse` / `Contact` / `Animation`）、
  显式顺序键 `OrderKey`、读写位掩码、确定性标记。执行顺序 = 按 `(Stage, OrderKey)` 排序，
  **与注册顺序无关**；
- 一致性套件：与存储、调度无关的纯函数 + 固定输入 + 期望状态哈希；宿主把数据喂进自己的
  ECS 后必须得到相同结果。

`ComponentId` 只允许在 `Count` 之前追加：编号是回放文件与宿主映射表的版本依据。
详见 [Docs/EcsContract.md](Docs/EcsContract.md)。

### 16.6 实现侧补充与留痕（由本仓库定义）

规范正文未写清、而实现已经冻结的语义，全部记在 [Docs/ImplementationNotes.md](Docs/ImplementationNotes.md)：
数值与更新率、接触预算与冲量求解、宿主接入前提、C ABI 设计决定。正文只保留六条结论：

- 求解器提供浮点与定点两条路径：跨平台逐位一致由定点路径承担（状态演算全程整数），
  浮点路径只承诺同一二进制内可复现。§5.3 的「跨编译器与跨平台的逐 bit 一致」据此改由定点路径承诺。
- **物理更新率与状态提交率分离**：物理率决定积分步长 $dt = 1/P$（默认 60 Hz，建议下限 40 Hz），
  提交率（20 / 60 / 64 / 128 tps，ticks per second）只决定多久采样一次状态；调度是闭式整数函数
  `steps(k) = floor((k+1)P/T) − floor(kP/T)`，无累加器、无浮点、长程不漂移。
- 积分的**逐项精确分解**（内核唯一公式）：`v1 = v0 + J/m` → `v2 = (v1 + a·dt)/(1 + k·dt)` →
  `p1 = p0 + ½(v1 + v2)·dt`；对「持续加速度」与「步首瞬时冲量」解析精确，对线性阻尼二阶且无条件稳定。
  `StepResult` / `FixedStepResult` 的 `EffectiveVelocity = (p1 − p0)/dt` 必须与位置推进共用同一个速度，
  否则接触扫掠与投影会与位置推进差 ½·a·dt。
- 位置积分采用梯形（Verlet）形式，恒定加速度下解析精确，因此**更新率不改变移动效果**；
  唯一仍与更新率有关的是事件时刻（步内事件按因果约定落在步首，位移误差 ≤ `|Δv|·dt`）。
- 内核依赖白名单（CNL 定标算术、xxHash 稳定哈希）是对 §16.3「`core` 不依赖第三方」的修订，
  依据「有经认证的实现就不自研」的复用策略；见 [Docs/Dependencies.md](Docs/Dependencies.md)。
- **未实现的旧口径入口**（不属于 §16.4 的公开 API）：`ProbeContacts(bones, probes, world)`、`ContactSensor`、`BlendTraction`、`SumWrench`、`Distribute`、`ApplyForcedMomentum`、`QuantizeState`、旧名 `BuildBudget`（现名 `Contacts::BuildContactBudget`）。内核**不做**几何查询：宿主把探针查询写成 `Contacts::ProbeRequestBatch`，在自家物理世界中执行 Overlap / Sweep，再把结果写回 `CollisionSnapshot`，内核只读快照（§5.1 A5）。强制动量不设独立入口，随 `StepInput::Impulse` 进入积分。`Contacts::ApplyTeleport` 已实现，但签名不含 `world`：终点结论由宿主写入 `TeleportEvent::Endpoint`。落实项见 [Docs/Roadmap.md](Docs/Roadmap.md)。

尚未在规范正文给出正式条款的条目（原「待规范补写」清单）、附录 B 的待定项与 M0–M4 的
退出门槛清单，集中在 [Docs/Roadmap.md](Docs/Roadmap.md)。

---

# 第五部分 · 交付与验收

## 17. 阶段划分

| 阶段 | 交付物 | 退出门槛 |
|---|---|---|
| M0 内核 | `Cbl/` 全模块 + 无引擎测试台 | 搜索器攻击测试通过；一致性 D1–D5 全过；三档连跳数值复现 |
| M1 宿主接入 | 单宿主 Backend，替换速度模型，沿用现有动画 | 实机测出 A-1～A-4；位移层增量 ≤ +50% |
| M2 接口对接 | 接通 §13.1 的四类感知量 + 脚滑 CI 指标 | 距离比指标报警生效；每角色总预算达标；P0–P3 分级生效 |
| M3 非人形切片 | 六足与指定多肢体垂直切片 | 同一数据格式、零分支代码；推腿转向为涌现；四条硬约束生效 |
| M4 数据规范 | LDF schema + 烘焙工具 + 编辑工具 | 同一 LDF 源文件可烘焙为不同宿主的运行时表 |

网络同步与回滚重放由网络层在 `Cbl/` 之上叠加，不在内核范围。跨平台与跨机器的逐位一致**不是**范围外项：定点路径已在内核内落地（`Core/Physics/FixedIntegrator.h`），由它承担 §5.3 的一致承诺；浮点路径只承诺同一二进制内可复现（§16.6）。

## 18. 验收标准

| # | 判据 | 验证方式 |
|---|---|---|
| S1 | 三个角色（人形写实 / 人形竞技 / 六足）使用同一套数据格式 | 代码审查：移动求解层无 `if (characterType == ...)` |
| S2 | 连跳三档在同一构建内通过改数值实现 | 三档实测保留率与 §12.1 模型偏差 ≤ ±5% |
| S3 | 距离比指标进 CI，25% 不匹配时报警 | 注入 5 m/s 代码 / 4 m/s 动画 → 比值 1.250 → 报警 |
| S4 | 六足的推腿转向为涌现 | 代码审查：无独立转向函数；改变推力分布即改变角速度 |
| S5 | 能量账本拦截模拟速度挂 | 注入阈值内的小幅加速，验证被账本发现 |
| S6 | 搜索器攻击测试未找到速度增益策略 | `max_gain < 1e-3 m/s over 60 s` |
| S7 | 位移层增量 ≤ +50%，且 ≤ 每角色总成本 +10% | 复现 §14.2 的测量 |

---

# 附录 A · 设计参数默认值

| 类别 | 参数 | 默认值 |
|---|---|---|
| 量化 | 速率量子 $q$ | 1/65536 m/s |
| 量化 | 位置量子 | 1/4096 m |
| 量化 | 重锁周期 | 60 tick |
| 积分 | $dt$ | 1/60 s |
| 摩擦 | $v_{eps}$ | 0.01 m/s |
| 摩擦 | $\mu$ | 0.9 |
| 转向 | $a_{pivot}$ | 20 m/s² |
| 转向 | $v_{pivot}$ | 1.5 m/s |
| 转向 | $\omega_{cap}$ | 30 rad/s |
| 空中 | `airMode` | `Physical` |
| 空中 | $P_{air}$ 档位 | 0 / 50 / 200 / 520 / 2000 W |
| 牵引 | `alpha`（接触驱动型） | 0（完全物理） |
| 牵引 | `mu_pattern` | 按模式声明 |
| 速度 | `v_target` 项目默认 | 5 m/s |
| 蓄力 | $t_{max}$（跳跃） | 0.1 s |
| 蓄力 | $t_{min}$ | 0 |
| 接触 | 探针频率 | 60 Hz |
| 接触 | 去抖帧数 | 2 |
| 接触 | 迟滞 | 2 cm |
| 接触 | `ContainmentProxy` 形状数 | ≤4 / 套 |
| 输入 | 通用缓冲窗口 | 150–200 ms |
| 输入 | 跳跃缓冲 | 0.08–0.18 s |
| 输入 | 土狼时间 | 0.05–0.2 s |
| 动画 | 距离比报警阈值 | ±5% |
| 动画 | 接触快照对齐 | 位移 tick 边界 |

**附录 B · 待定项**已移出规范正文，见 [Docs/Roadmap.md](Docs/Roadmap.md)。
