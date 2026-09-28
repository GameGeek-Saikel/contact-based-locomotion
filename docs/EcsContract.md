# ECS 接入契约

> **适用范围**：宿主引擎侧 ECS（实体、原型、查询、调度）与内核的接缝。
> **权威性**：约束性——对「宿主怎么接」有强制力；条款来源是 [CBL架构实现规范.md](../CBL架构实现规范.md) §16.5，冲突时以规范为准。
> **状态**：契约与一致性套件已落地（M0）；宿主侧接入属 M1，见 [Roadmap.md](Roadmap.md)。
> **最后核对**：2026-09-28，对照 `core/include/cbl/Ecs/` 与 `test/ecs/`。
> **相关文档**：宿主坐标与快照写入 [HostIntegration.md](HostIntegration.md)、C 侧绑定 [CAbi.md](CAbi.md)。
> **维护约定**：契约细节只在规范 §16.5 与本文件各写一次；引擎映射的**操作步骤**写给 HostIntegration。

内核**不实现** ECS：实体、原型、查询与调度由各宿主引擎自己实现。本仓库只交付跨引擎稳定的契约与验证套件。

## 1. 仓库交付的三件东西

| 交付物 | 位置 | 作用 |
|---|---|---|
| 组件契约 | `cbl/Ecs/ComponentContract.h` | 编号 → 名字、字节大小、对齐、可平凡复制、标准布局、单位 |
| 系统契约 | `cbl/Ecs/SystemContract.h` | 阶段、`OrderKey`、读写位掩码、确定性标记；`ValidateSystemTable()` 做自检 |
| 一致性套件 | `test/ecs/ConformanceKitTest.cpp` + `test/support/TestWorlds.h` | 同一批输入在 AoS（结构体数组）、紧凑字节、分块三种存储形状下必须逐位一致 |

内核系统本身是与存储无关的纯函数：`Physics::Step(const StepInput&) -> StepResult`。
宿主把自己的数据取出来、调用它、再写回去即可；内核不要求任何容器、资源标识符或原型形状。

## 2. 硬规则

1. **组件编号只许追加**：`EComponentId` 只允许在 `Count` 之前追加，不得改写或重排——
   编号是回放文件与宿主映射表的版本依据。新增组件必须同时补 `ComponentSchemas` 条目并在宿主侧验证布局；
   删除编号需要提升回放格式版本号（回放格式尚无 version 字段，属 [Roadmap.md](Roadmap.md)）。
2. **执行顺序 = 按 `(Stage, OrderKey)` 升序**，注册顺序不影响结果
   （测试 `SystemTable.ScheduleIsIndependentOfRegistrationOrder`）。
3. **同阶段写 / 写重叠必须串行**：宿主按 `OrderKey` 串行执行；只有读写集合不冲突的系统才可并行。
4. **每个系统都必须读或写至少一个组件**，避免无依赖的隐式顺序假设。
5. **内核只接受确定性系统**：`bDeterministic = true`，否则 `ValidateSystemTable` 拒绝。
6. **启动期自检**：`Ecs::ValidateComponentSchemas()` 与 `Ecs::ValidateSystemTableEntries()` 必须在接线时调用一次。

## 3. 接入步骤

1. 把 `Physics::CanonicalState`（48 字节）与 `Locomotion::InputSnapshot`（8 字节）声明为宿主的组件类型，保持字节布局一致。
2. 按 `SystemTable` 的 `(Stage, OrderKey)` 注册系统，并让调度器按该顺序建立依赖边。
3. 用 `Reads` / `Writes` 掩码决定只读视图与可写视图：其余系统只能拿到只读状态。
4. 用一致性套件回归：把同一批输入喂进宿主 ECS，比较状态哈希。

各引擎的 ECS 映射（Unity DOTS 的 `IComponentData` / `ISystem`、Unreal Mass 的 `FMassFragment` /
`FMassProcessor`、Godot 的自研节点、EnTT / flecs 的视图）与坐标换算一起写在
[HostIntegration.md](HostIntegration.md) §10；本文件不再重复。
