# 内核数据架构（M0-A）

## 1. 定位

`core/` 是引擎无关的位移内核。M0-A 只交付**数据架构层**：规范化状态、量化与误差反馈、
有理数 tick、最小动力学闭环、稳定哈希与回放帧、以及 ECS 接入契约。接触契约（M0-B/B1）
与权威仲裁（M0-B/B2）已随后落地；牵引与运动模式属于 M0-B 及之后。

## 2. 分层与数据流

```
宿主 ECS 查询
      ↓ ProbeRequestBatch（按探针批量，宿主在自家物理世界里查询）
CollisionSnapshot（宿主写、内核只读：扁平热/冷池 + 每 actor 索引，两级确定性截断）
      ↓ CanonicalState（值语义，48 字节）
导入工位层  →  ① 瞬时冲量  ② 持续加速度  ③ 隐式阻尼  →  梯形位移（逐项精确分解）
      ↓ 量化回写 + 残差回灌 + 周期重锁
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
```

依赖方向：`ecs` → `state` / `input`；`impulse` → `state` / `time` / `numeric` / `fixed`；
`consistency` → `state`；`contact` → `fixed`（只复用既有量子）/ `consistency`（内容哈希走既有 XXH64 通道）；
`authority` → `state` / `contact`（门控语义复用 `EContactKind`）/ `fixed`（复用既有量子），且**禁止反向**
（`state` / `contact` 不依赖 `authority`）；B2 实际只包含 `contact` 与 `fixed`，`state` 的 `MovementMode` /
`StateSet` 接入属后续步骤。`fixed` / `numeric` 不依赖上层。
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
| Intent / Contact / Animation | — | M0-B / M2 |
| Authority | 契约与仲裁（`authority/AuthorityGrant.h` 的 `Authority::Arbitrate`） | 已实现；未注册 ECS 系统、未接入 `Impulse::Step` |
| Impulse | `ProjectEnergyBudget`(10) → `IntegrateMomentum`(20) → `RelockQuantizedState`(30) | 已实现 |

阶段内按 `OrderKey` 串行；整表校验（唯一顺序键、合法编号、写集合 ⊆ 组件表、必须确定性）
由 `Ecs::ValidateSystemTable` 完成，并有测试覆盖。

## 6. M0-B 预留接口位

- `authority/`：规范 §10.3 四条裁决规则（排序键 / 合成模式 / `budgetScope` 预算与 `vMax` /
  高优先级取消发力）与 §10.2 四项输入一致性校验已完成（M0-B/B2）；`MotionIntent`（§15.1）与
  接入 `Impulse::Step` 属后续步骤；§15.1 的 `budgetScope` 与 `EOwnerKind::None` 是已批准扩展，
  待规范 §16.6 补写。
- `contact/`：`SubBody`、探针与去抖、`ContactBudget`、力加总；优先复用 Jolt（MIT）的
  `CharacterVirtual` 或引擎自带的查询接口，而不是自研 collide-and-slide。
- `constraint/` / `locomotion/`：转向曲线、介质表、`LocomotionPattern`、`TractionBlend`。
- `DisplacementLedger` / `TeleportEvent` / `ForcedMomentum`：账本数据（规范 §12.2）。
- ~~定点工位层~~：已完成（`impulse/FixedIntegrator.h`）；剩下的是把定点黄金向量接到三系统 CI 比对。
