# 内核架构

> **适用范围**：`Cbl/`（引擎无关内核）与 `Demo/Host/Geometry`（参考几何适配器）的模块划分、依赖方向、不变量与实现进度。
> **权威性**：说明性——解释现状；模块边界与不变量的**规范条款**在 [CBL架构实现规范.md](../CBL架构实现规范.md) §2、§16。
> **状态**：M0 全部模块已落地并通过退出门槛（B1–B8）；未实现部分见 [Roadmap.md](Roadmap.md)。
> **最后核对**：2026-09-29，逐条对照 `Cbl/` 目录与 `Test/Framework/KernelDependencyTest.cpp`。
> **相关文档**：数值口径 [NumericModel.md](NumericModel.md)、宿主接入 [HostIntegration.md](HostIntegration.md)、测试 [Testing.md](Testing.md)。
> **维护约定**：模块目录变更是契约变更：先改规范 §16.2，再改代码，最后回来更新本文的依赖表。

## 1. 定位

`Cbl/` 是引擎无关的位移内核：只吃定标整数与值语义的 POD（Plain Old Data，纯数据），不依赖引擎、图形、文件系统、挂钟，
也不做几何查询。宿主在自己的物理世界里完成 broadphase / narrowphase，把结果整理成
`CollisionSnapshot` 交给内核；内核返回新的规范化状态与账本。

内核的求解接口是纯函数：`Physics::Step(const StepInput&) -> StepResult`。**规范化状态 `Physics::CanonicalState`（规范名 `MomentumState`）是位移的唯一真值来源**，
没有就地修改接口，也没有全局可变状态。

## 2. 分层与数据流

```
宿主 ECS 查询
      ↓ Contacts::ProbeRequestBatch（按探针批量，宿主在自家物理世界里查询）
Contacts::CollisionSnapshot（宿主写、内核只读：扁平热 / 冷池 + 每 actor 索引，两级确定性截断）
      ↓ Contacts::BuildContactBudget（规范 §9.4：参与集两帧迟滞 → 逐点 N_k、F_traction = Σ μ_k·N_k）
      ↓ Contacts::SolveContacts（规范 §9.9）
            主动通道 JActive：grant 授权冲量，过 Physics::ProjectEnergy（含制动优先）
            被动通道 JPassive：法向 + 摩擦约束反力，不过功率预算
      ↓ Contacts::ContactWrench（J/T 与两通道分量）/ ContactLedger（两通道、α、能量）
      ↓ J_int = JActive + JPassive（恒按 ContactKey 升序归约）
Physics::CanonicalState（值语义，48 字节）
Physics::StepAuthorized（主动已投影、被动不投影；与 Step 除投影外逐位相同）
      → 工位层 Physics::{WorkingState, FixedWorkingState}
      → ① 瞬时冲量  ② 持续加速度  ③ 隐式阻尼  → 梯形位移（逐项精确分解）
      ↓ EffectiveVelocity × dt（本 tick 期望位移）
Contacts::Slide 扫掠状态机（SlideCommand → 宿主扫掠 → SweepHit → ContinueSlide：τ 子步 + 投影 + 台阶 + 去穿透）
      ↓ DisplacementLedger + 超限裁剪诊断        ↓ TeleportEvent（置位 + 终点结论 + 重钳制 + speedPolicy）
Physics::CanonicalState + 工位层
      ↓ Replay::{StateHash, ReplayFrame} / 黄金向量
```

工位层只承载 tick 内的高精度值与残差；它是模拟状态的一部分，回滚时必须一起快照
（`Rollback` 测试覆盖）。

## 3. 模块与依赖

`Cbl/Core/` 下是认识「移动」的模块，`Cbl/Math/`、`Cbl/Ecs/`、`Cbl/Abi/` 与内核本体平级（规范 §16.2）；
每个模块的**头文件与实现同目录**，目录名即命名空间段（`Core/` 只是目录分组，不进命名空间）：

| 模块 | 命名空间 | 内容 |
|---|---|---|
| `Cbl/Core/Contacts/` | `Cbl::Kernel::Contacts` | 接触契约与快照、探针请求、宿主坐标约定、支撑判定与支撑帧、接触预算、冲量求解、对等耦合、collide-and-slide |
| `Cbl/Core/Locomotion/` | `Cbl::Kernel::Locomotion` | 位移权威授权与四条仲裁规则、输入快照、运动意图、输入归并、冲量档（§8）、运动模式表与地形牵引混合（§9.6 / §9.10）、强制位移通道与独立账本 |
| `Cbl/Core/Physics/` | `Cbl::Kernel::Physics` | 规范化状态与状态算子、浮点与定点工位层、介质参数、能量预算、两条积分器 |
| `Cbl/Core/Replay/` | `Cbl::Kernel::Replay` | XXH64 封装、显式字段序状态哈希、回放帧 |
| `Cbl/Core/Time/` | `Cbl::Kernel::Time` | 提交率配置、物理率与闭式整数调度、tick 时钟 |
| `Cbl/Math/` | `Cbl::Kernel::Math` | 量子表与误差解析式、浮点 ↔ 定标整数转换、定点算术、标量别名 |
| `Cbl/Ecs/` | `Cbl::Kernel::Ecs` | 组件编号与契约表、系统契约表与校验 |
| `Cbl/Abi/` | `Cbl::Kernel::Abi`（对外为 C 符号） | 稳定 C ABI 门面，见 [CAbi.md](CAbi.md) |

对外包含入口是 **`Cbl/Cbl.h`**（总入口头）：一行包含全部公开模块头，是 C++ 宿主唯一需要记住的包含路径。
规范 §16.2 把模块目录定为稳定契约、把具体头文件名排除在契约之外，因此业务代码应包含 `Cbl/Cbl.h`，
而不是逐个包含模块头；`Detail/` 下的内部头不属于契约。C ABI 消费者改为包含 `<Cbl/Abi/CblAbi.h>`
（见 [CAbi.md](CAbi.md)），那是另一套二进制契约。

`Demo/Host/Geometry/` 是宿主侧参考适配器（命名空间 `Cbl::Host::Geometry`，CMake 目标 `CBL::HostGeometry`），
不含 GPU 与第三方，由 `CBL_BUILD_KERNEL` 门控，供 Demo、宿主一致性套件与基准共用。

`Demo/Host/Backend/` 是 M1 的**无引擎宿主后端**（命名空间 `Cbl::Host::Backend`，CMake 目标 `CBL::HostBackend`），
同样由 `CBL_BUILD_KERNEL` 门控：它把「探针 → 快照 → 支撑 → 接触求解 → 容纳扫掠」的闭环接起来，
但不依赖窗口、GPU 或引擎，因此测试与基准可以在 `CBL_BUILD_DEMO=OFF` 的构建里直接复用它。

**依赖方向**（箭头指向被依赖方，禁止反向）：

```
Abi        → Contacts/{Snapshot, Solve, Support}, Locomotion/Authority,
             Physics/Integrator, Replay/StateHash
Contacts   → Math, Replay（内容哈希走既有 XXH64 通道）, Time（迟滞与滑动的 tick 配置）
Contacts/Solve → Physics（ProjectEnergy / Step / StepAuthorized）, Locomotion（AuthorityGrant::GateMask）
Contacts/Slide → Physics（TeleportEvent 的规范化回写）, Time（恒定物理步长）
Locomotion → Contacts（门控语义复用 ContactKind、牵引预算视图）, Math, Physics（能量预算与状态算子）
Ecs        → Physics / Locomotion（组件契约只引用它们的类型）
Replay     → Physics / Locomotion（状态哈希与回放帧）
Physics    → Math / Time
Math, Time → （无内核内依赖）
```

三条硬约束：

1. `Abi/` 是最外层门面：任何内核核心模块都**不得** include `Abi/`；只有 `CblAbi.cpp` 允许对镜像类型
   与内核类型做零拷贝布局重解释（非 MSVC 内核目标以 `-fno-strict-aliasing` 编译兜底）。
2. `Math/` 与 `Time/` 不依赖上层模块；`Math/` 不依赖任何其它内核模块。
3. 内核整体不依赖 `Demo/`、图形、文件系统与挂钟；第三方只允许白名单内的 CNL 与 xxHash
   （见 [Dependencies.md](Dependencies.md)）。

如实说明自动检查的边界：配置期的静态约束检查只覆盖禁用构造、文件头约定与依赖白名单，
`Test/Framework/KernelDependencyTest.cpp` 只验证 CNL / xxHash 可用、且测试二进制不含引擎头；
**上述依赖方向目前没有自动检查**。新增依赖边必须先改本节与规范 §16.3，并靠评审保证不出现反向边。

## 4. 不变量

本节编号 1–8 **只在本文件内部使用，不是规范条款编号**；对应条款见规范 §2、§5.2、§16。

| # | 不变量 | 保障方式 |
|---|---|---|
| 1 | 位移只有一个来源（`CanonicalState`） | 值语义 API + 无就地修改接口 + 无全局可变状态（静态检查） |
| 2 | `CanonicalState` 恒为 48 字节、8 字节对齐、无隐式填充 | 显式保留字段 + `static_assert` + 偏移断言 |
| 3 | 速率非负；方向退化时速度归零或回退 +X | `ClampSpeed` / `NormalizeDirection` 的契约与测试 |
| 4 | 重锁只作用于速率与角速度 | `RelockDown` 的输入结构 + 专项测试 |
| 5 | 求解是纯函数 | 交错运行 == 串行运行；回滚重放逐位一致 |
| 6 | 交换格式与内存布局解耦 | 显式小端序列化 + 字节往返测试 |
| 7 | 物理更新率恒定且可配；提交率与渲染帧率不改变轨迹 | 闭式整数调度 + 梯形（Verlet）位置积分（专项测试断言） |
| 8 | 同一内容 ⇒ 逐位相同字节（POD 无隐式填充） | 垃圾背景填充守卫（`PodPadding`）+ 快照整字节确定性 |

## 5. 执行阶段与实现状态

阶段编号与顺序键由 `Ecs::SystemTable` 定义，执行顺序 = 按 `(Stage, OrderKey)` 升序，
**与注册顺序无关**。当前表里登记了 5 条内核系统：

| 阶段 | 已登记系统 | 状态 |
|---|---|---|
| Input | `MergeInputSnapshot`(10) | 已实现（`Locomotion::MergeInputSnapshot`，M1） |
| Intent | `ResolveIntent`(10) | 契约已登记；意图解析的宿主侧实现见 `Demo/Host/Backend`，内核侧按需扩展 |
| Authority | `Locomotion::Arbitrate`（§10.3 四条规则 + §10.2 一致性校验） | 已实现；**未**注册为 ECS 系统 |
| Contact | `Contacts::BuildContactBudget`(10) → `Contacts::SolveContacts`(20) → `Contacts::StepWithContacts`(30) | 已实现；**未**注册为 ECS 系统 |
| Impulse | `ProjectEnergyBudget`(10) → `IntegrateMomentum`(20) → `RelockQuantizedState`(30) | 已实现 |

介质与转向曲线表已落成数据表（`Locomotion/LocomotionPattern.h`）；仍未实现的内核能力（接触 QP 与下采样、
六足垂直切片、LDF）不在本文展开，清单见 [Roadmap.md](Roadmap.md)。
