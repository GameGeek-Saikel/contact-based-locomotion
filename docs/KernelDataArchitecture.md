# 内核数据架构（M0-A）

## 1. 定位

`core/` 是引擎无关的位移内核。M0-A 只交付**数据架构层**：规范化状态、量化与误差反馈、
有理数 tick、最小动力学闭环、稳定哈希与回放帧、以及 ECS 接入契约。接触契约（M0-B/B1）、
权威仲裁（M0-B/B2）、接触聚合与支撑判定（M0-B/B3）、包含层 collide-and-slide 与 `TeleportEvent`
（M0-B/B4）、接触预算 / 冲量求解 / 对等耦合三档（M0-B/B5）已随后落地；材质表与运动模式
（`LocomotionPattern`、`TractionBlend`）属于 M0-B 及之后。

## 2. 分层与数据流

```
宿主 ECS 查询
      ↓ ProbeRequestBatch（按探针批量，宿主在自家物理世界里查询）
CollisionSnapshot（宿主写、内核只读：扁平热/冷池 + 每 actor 索引，两级确定性截断）
      ↓ §9.4 ContactBudget（参与集两帧迟滞 → 逐点 N_k、F_traction = Σ μ_k·N_k、牵引记账）
      ↓ §9.9 SolveContacts：主动通道 JActive（grant 授权冲量，过 §7.1 ProjectEnergy，含制动优先）
                             + 被动通道 JPassive（法向 + 摩擦约束反力，不过功率预算）
      ↓ ContactWrench（J/T 与两通道分量）/ ContactLedger（两通道、α、能量）
      ↓ J_int = JActive + JPassive（恒按 ContactKey 升序归约）
      ↓ CanonicalState（值语义，48 字节）
Impulse::StepAuthorized（主动已投影、被动不投影；与 Step 除投影外逐位相同）→ 导入工位层
      →  ① 瞬时冲量  ② 持续加速度  ③ 隐式阻尼  →  梯形位移（逐项精确分解）
      ↓ EffectiveVelocity × dt（本 tick 期望位移）
扫掠状态机（SlideCommand → 宿主扫掠 → SweepHit → ContinueSlide，τ 子步 + 投影 + 台阶 + 去穿透）
      ↓ 位移账本 + 超限裁剪诊断          ↓ TeleportEvent（置位 + 终点校验结论 + 重钳制 + speedPolicy）
CanonicalState + WorkingState
      ↓
哈希 / 回放帧 / 黄金向量
```

- **规范化状态是唯一位移真值来源**（规范 §6.2）。内核的求解接口是值语义的纯函数
  （`Impulse::Step(const StepInput&) -> StepResult`），不提供就地修改接口，也没有任何全局状态。
- 工位层（`Numeric::WorkingState`）只承载 tick 内的高精度值与残差；它是模拟状态的一部分，
  回滚时必须一起快照（`Rollback` 测试覆盖）。

## 3. 模块与依赖

```
core/include/cbl/
  fixed/        Quanta.h             量子表与误差解析式
                Quantization.h/.cpp  浮点 ↔ 定标整数、残差、向下重锁
                FixedMath.h/.cpp     定点工位层原语（舍入乘除、移位、整数平方根、边界换算）
  numeric/      Cnl.h                第三方库封装 + 标量别名
                WorkingState.h/.cpp  浮点工位层与残差
                FixedWorkingState.h  定点工位层与残差（全整数）
  state/        CanonicalState.h     48 字节规范化状态（布局冻结）
                StateOps.h/.cpp      构造、速度读取、限速、方向归一化、重锁
  time/         TickConfig.h         状态提交率（20/60/64/128 tps）与有理步长
                StepSchedule.h/.cpp  物理更新率与闭式整数调度（恒定 dt，不漂移）
                TickClock.h/.cpp     提交 tick 与物理步计数（不读挂钟）
  authority/    AuthorityGrant.h/.cpp 位移权威授权、四条仲裁规则、确定性仲裁
  impulse/      MediumResponse.h     介质参数
                EnergyBudget.h/.cpp  能量预算投影（规范 §7.1）
                Integrator.h/.cpp    单 tick 求解（浮点工位层）
                FixedIntegrator.h/.cpp  单 tick 求解（定点工位层，跨平台逐位一致）
  consistency/  HashBytes.h/.cpp     XXH64
                StateHash.h/.cpp     显式字段序序列化 + 状态哈希
                ReplayLog.h          回放帧（24 字节）与字节往返
  ecs/          ComponentId.h        组件编号与访问位
                ComponentSchema.h    组件契约表
                SystemDescriptor.h   系统契约（阶段、顺序键、读写集合）
                SystemTable.h/.cpp   契约表与校验
  input/        InputSnapshot.h      8 字节量化输入快照
  contact/      ContactTypes.h       接触枚举、热/冷分区与量子（穿透 1/2^24 m、法线 Q0.15、τ 1/2^20）
                CollisionSnapshot.h  扁平接触池 + 每 actor 索引（默认 64 actor/512 接触）、两级确定性溢出、顺序无关内容哈希
                ProbeRequest.h       宿主 broadphase 的 SoA 探针请求批次
                HostConvention.h     带符号轴置换 + 有理尺度：Unity / Godot / Unreal 精确换算
                SupportPolicy.h      支撑判定策略（去抖 2 帧、迟滞 2 cm、台阶高、皮肤）
                SupportFrame.h/.cpp  接触聚合与支撑判定（聚合法线、支撑多边形、迟滞、牵引基；B3）
                ContactBudget.h/.cpp 接触预算：逐点 N_k 分配（两模型）、两帧迟滞、F_traction 与牵引记账（B5）
                ImpulseSolve.h/.cpp  接触冲量求解：摩擦锥 / 执行器上限 / 能量预算投影 / 力旋量；StepWithContacts（B5）
                PeerCoupling.h/.cpp  对等耦合三档：对称分担、位置外推、推测性接触、失效检测（B5）
                Slide.h/.cpp         collide-and-slide 状态机、位移账本、TeleportEvent（B4）
  capi/         CblAbi.h/.cpp        稳定 C ABI 门面：POD 镜像（布局由 static_assert 冻结）+ cbl_* 纯转发（B6a）
```

依赖方向：`ecs` → `state` / `input`；`impulse` → `state` / `time` / `numeric` / `fixed`；
`consistency` → `state`；`contact` → `fixed`（只复用既有量子）/ `consistency`（内容哈希走既有 XXH64 通道）；
`contact/Slide` 另依赖 `state`（`TeleportEvent` 的规范化状态与规范化回写）与 `time`（恒定物理步长 `TickDelta`，
把去穿透速率折算成每 tick 位移）；
`authority` → `state` / `contact`（门控语义复用 `EContactKind`）/ `fixed`（复用既有量子）；B2 实际只包含
`contact` 与 `fixed`，`state` 的 `MovementMode` / `StateSet` 接入属后续步骤。**B5 新增两条边**：
`contact/ImpulseSolve` → `impulse`（`ProjectEnergy` 与 `Step`）与 `contact/ImpulseSolve` → `authority`
（`AuthorityGrant::GateMask` 门控）；`ContactBudget` 与 `PeerCoupling` 仍只依赖 `fixed` / `time` / `state`，
`state` 与 `contact/ContactBudget` 不依赖 `authority`。规范 §16.3 的「禁止反向」据此修订，已记入 §16.6 待补。
`fixed` / `numeric` 不依赖上层。
`capi`（B6a）是**最外层门面**：`capi` → **其余所有模块**（`state` / `numeric` / `impulse` / `time` /
`authority` / `contact` / `consistency`），且**禁止反向**——任何内核核心模块都不得 include `capi/`；
`CblAbi.cpp` 是唯一允许对镜像类型与内核类型做零拷贝布局重解释的地方（非 MSVC 内核目标以
`-fno-strict-aliasing` 编译，见 `cmake/CBLHelpers.cmake`）。
内核不依赖 `demo/`、图形、文件系统或挂钟，也不依赖任何几何/物理库。

## 4. 不变量

| # | 不变量 | 保障方式 |
|---|---|---|
| 1 | 位移只有一个来源（`CanonicalState`） | 值语义 API + 无就地修改接口 + 无全局可变状态（静态检查） |
| 2 | `CanonicalState` 恒为 48 字节、8 字节对齐、无隐式填充 | 显式保留字段 + `static_assert` + 偏移断言 |
| 3 | 速率非负；方向退化时速度归零或回退 +X | `ClampSpeed` / `NormalizeDirection` 的契约与测试 |
| 4 | 重锁只作用于速率与角速度 | `RelockDown` 的输入结构 + 专项测试 |
| 5 | 求解是纯函数 | 交错运行 == 串行运行；回滚重放逐位一致 |
| 6 | 交换格式与内存布局解耦 | 显式小端序列化 + 字节往返测试 |
| 7 | 物理更新率恒定且可配；提交率与渲染帧率不改变轨迹 | 闭式整数调度 + Verlet 位置积分（专项测试断言） |

## 5. 执行阶段（规范 §4）

| 阶段 | 本阶段系统 | 状态 |
|---|---|---|
| Input | `MergeInputSnapshot` | 契约已定义；归并实现属 M0-B |
| Intent / Animation | — | M0-B / M2 |
| Authority | 契约与仲裁（`authority/AuthorityGrant.h` 的 `Authority::Arbitrate`） | 已实现；未注册 ECS 系统 |
| Contact | `BuildContactBudget`(10) → `SolveContacts`(20)（§4 步骤 5.3–5.5） → `StepWithContacts`(30) | 已实现（B5）；未注册 ECS 系统 |
| Impulse | `ProjectEnergyBudget`(10) → `IntegrateMomentum`(20) → `RelockQuantizedState`(30) | 已实现 |

阶段内按 `OrderKey` 串行；整表校验（唯一顺序键、合法编号、写集合 ⊆ 组件表、必须确定性）
由 `Ecs::ValidateSystemTable` 完成，并有测试覆盖。

## 6. M0-B 预留接口位

- `authority/`：规范 §10.3 四条裁决规则（排序键 / 合成模式 / `budgetScope` 预算与 `vMax` /
  高优先级取消发力）与 §10.2 四项输入一致性校验已完成（M0-B/B2）；`MotionIntent`（§15.1）与
  接入 `Impulse::Step` 属后续步骤；§15.1 的 `budgetScope` 与 `EOwnerKind::None` 是已批准扩展，
  待规范 §16.6 补写。
- `contact/`：接触契约（B1）、聚合与支撑判定（B3）、包含层 collide-and-slide（B4）与
  **接触预算 / 冲量求解 / 对等耦合三档（B5）**均已落地：`contact/ContactBudget.h`（§9.4 的 `N_k`
  分配与牵引记账）、`contact/ImpulseSolve.h`（§9.9 的摩擦锥 / 执行器上限 / §7.1 投影 / `ContactWrench`
  与 `StepWithContacts`）、`contact/PeerCoupling.h`（计划 §3 D13 与 N19–N21）。`SubBody` 规格本身
  （§9.2）仍由宿主以自己的探针配置承担，内核只吃 `CollisionSnapshot`、`SupportFrame` 与 `ThrustLimit` 表。
- `constraint/` / `locomotion/`：转向曲线、介质表、`LocomotionPattern`、`TractionBlend`。
- `DisplacementLedger` / `TeleportEvent` 已随 B4 落地（`contact/Slide.h`，规范 §12.2 / §4 步骤 5.7–5.8）；
  `ForcedMomentum` 与账本登记仍属后续步骤。
- ~~定点工位层~~：已完成（`impulse/FixedIntegrator.h`）；剩下的是把定点黄金向量接到三系统 CI 比对。
